"""Interpret final candidate decisions without confusing registration and PCM."""
from collections import Counter, deque
from dataclasses import dataclass
import re
import unicodedata


REASONS = {
    'low_overlap': ('重叠率或内点数未达到阈值', 'Overlap or inlier count below threshold'),
    'high_inlier_mse': ('内点均方误差超出阈值', 'Inlier MSE exceeds threshold'),
    'degenerate_geometry': ('几何退化，约束不足', 'Degenerate geometry / insufficient constraints'),
    'gicp_not_converged': ('GICP 未收敛', 'GICP did not converge'),
    'excessive_refinement': ('精配准平移或旋转修正过大', 'Refinement translation or rotation too large'),
    'invalid_initial_transform': ('初始变换无效', 'Invalid initial transform'),
    'few_gicp_points': ('GICP 输入点数不足', 'Too few GICP input points'),
    'few_points': ('输入点数不足', 'Too few input points'),
    'invalid_kiss_matcher_transform': ('KISS-Matcher 变换无效', 'Invalid KISS-Matcher transform'),
    'few_kiss_matcher_pairs': ('KISS-Matcher 对应点不足', 'Too few KISS-Matcher correspondences'),
    'few_coarse_inliers': ('粗配准内点不足', 'Too few coarse inliers'),
    'coarse_rmse_exceeded': ('粗配准残差超限', 'Coarse RMSE exceeds threshold'),
}
DECISION = re.compile(r'^Query (\d+) <- (\d+) (\S+).*\bgraph=(selected|not_selected)\b')
QUERY_STATUS = re.compile(r'^QueryStatus query=(\d+) reason=(\w+)$')
QUERY_REASONS = {
    'cooldown': ('回环冷却间隔内', 'Within loop cooldown'),
    'empty_query_descriptor': ('查询帧描述子为空', 'Empty query descriptor'),
    'no_history': ('无可检索的历史帧', 'No eligible historical frames'),
    'outside_optimized_radius': ('优化轨迹检索半径内无候选', 'No history within the optimized pose radius'),
    'existing_loops_only': ('范围内候选均已有回环约束', 'All nearby pairs already have loop constraints'),
    'empty_history_descriptors': ('候选历史帧描述子均为空', 'All matching history descriptors are empty'),
    'descriptor_threshold': ('无候选通过描述子评分', 'No candidate passed descriptor scoring'),
    'overlapping_submaps': ('源子图与候选子图共享帧', 'Source and candidate submaps share frames'),
    'registration_rejected': ('所有候选配准均被拒绝', 'All candidate registrations were rejected'),
    'graph_not_selected': ('配准通过，插入时未被图优化选中', 'Registration passed, graph did not select it at insertion'),
    'graph_selected': ('插入时被图优化选中', 'Selected by graph at insertion'),
}
ANSI = re.compile(r'\x1b\[[0-9;]*m')


@dataclass
class LogEntry:
    raw: str
    kind: str = 'info'
    query: int | None = None
    history: int | None = None
    reason: str = ''

    @property
    def severity(self):
        if self.kind == 'accepted':
            return 'success'
        if self.kind == 'rejected' or self.reason == 'cooldown':
            return 'warning'
        if self.raw.upper().startswith(('ERROR:', 'FATAL:', 'TRACEBACK')):
            return 'error'
        return 'info'

    def text(self, language):
        if self.query is None:
            return self.raw
        zh = language == 'zh'
        if self.kind == 'query_status':
            label = QUERY_REASONS.get(self.reason, (self.reason, self.reason))[0 if zh else 1]
            return f'帧 {self.query} · {label}' if zh else f'Frame {self.query} · {label}'
        status = ('接收' if zh else 'ACCEPT') if self.kind == 'accepted' else ('拒绝' if zh else 'REJECT')
        if self.kind == 'accepted':
            explanation = ('配准质量通过，图优化已选中' if zh else 'Registration passed; selected by graph solver')
        elif self.reason == 'accepted':
            explanation = ('配准通过，但 PCM 未选中该回环' if zh else 'Registration passed; PCM did not select this loop')
        else:
            explanation = REASONS.get(self.reason, (self.reason, self.reason))[0 if zh else 1]
        metrics = ' '.join(re.findall(r'\b(?:overlap|current)=\S+', self.raw))
        return f'[{status}] {self.history} -> {self.query}\n{explanation}\n{self.reason}  {metrics}'


class LoopLog:
    def __init__(self):
        self.entries = deque(maxlen=50)
        self.decisions = {}
        self.query_outcomes = Counter()
        self.final_new = self.final_total = None

    def append(self, line):
        line = ANSI.sub('', line).strip()
        if not line:
            return
        match = DECISION.match(line)
        query_status = QUERY_STATUS.match(line)
        if match:
            query, history, reason, graph = match.groups()
            # A selected graph edge must also have passed geometric registration.
            accepted = reason == 'accepted' and graph == 'selected'
            entry = LogEntry(line, 'accepted' if accepted else 'rejected', int(query), int(history), reason)
            self.decisions[(entry.history, entry.query)] = entry
        elif query_status:
            query, reason = query_status.groups()
            self.query_outcomes[reason] += 1
            if reason in ('registration_rejected', 'graph_not_selected', 'graph_selected'):
                return  # The log already contains the decisions for each attempted pair.
            entry = LogEntry(line, 'query_status', int(query), reason=reason)
        else:
            entry = LogEntry(line)
        self.entries.append(entry)

    @property
    def accepted(self):
        return sum(entry.kind == 'accepted' for entry in self.decisions.values())

    @property
    def rejected(self):
        return len(self.decisions) - self.accepted

    def finalize(self, report):
        self.final_new = int(report['new_final_selected_loops'])
        self.final_total = int(report['final_active_loops'])
        self.query_outcomes = Counter(report['query_outcomes'])

    def brief_summary(self, language):
        zh = language == 'zh'
        total = sum(self.query_outcomes.values())
        if not total:
            return '等待补检' if zh else 'Awaiting queries'
        failures = Counter(entry.reason for entry in self.decisions.values() if entry.reason != 'accepted')
        reasons = [f'{REASONS.get(reason, (reason, reason))[0 if zh else 1]} ({count})'
                   for reason, count in failures.most_common(2)]
        summary = f'已检查 {total:,} 帧' if zh else f'{total:,} frames checked'
        if reasons:
            summary += ('\n主要拒绝原因 · ' if zh else '\nTop rejections · ') + ' / '.join(reasons)
        return summary

    def query_summary(self, language):
        zh = language == 'zh'
        if not self.query_outcomes:
            return ''
        total = sum(self.query_outcomes.values())
        lines = [f'补检诊断（已检查 {total} 帧）' if zh else f'Diagnostics ({total} frames checked)']
        for reason, count in self.query_outcomes.most_common():
            label = QUERY_REASONS.get(reason, (reason, reason))[0 if zh else 1]
            lines.append(f'{count} · {label}')
        failures = Counter(entry.reason for entry in self.decisions.values() if entry.reason != 'accepted')
        if failures:
            lines.append('配准拒绝原因（候选数）' if zh else 'Registration rejection (candidate counts)')
            for reason, count in failures.most_common(3):
                label = REASONS.get(reason, (reason, reason))[0 if zh else 1]
                lines.append(f'{count} · {label}')
        return '\n'.join(lines)


def wrap_log(text, width=55):
    """Wrap by display width so Chinese and English both fit the small panel."""
    lines = []
    for paragraph in text.splitlines():
        line, size = '', 0
        for char in paragraph:
            step = 2 if unicodedata.east_asian_width(char) in ('W', 'F') else 1
            if size + step > width:
                lines.append(line); line, size = '', 0
            line += char; size += step
        lines.append(line)
    return '\n'.join(lines)
