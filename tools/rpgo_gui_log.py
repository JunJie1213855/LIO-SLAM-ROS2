"""Interpret final candidate decisions without confusing registration and PCM."""
from collections import deque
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
    'few_features': ('有效 FPFH 特征不足', 'Too few valid FPFH features'),
    'few_fpfh_pairs': ('FPFH 对应点不足', 'Too few FPFH correspondences'),
    'degenerate_pairs': ('粗配准对应点退化', 'Degenerate coarse correspondences'),
    'invalid_teaser_transform': ('TEASER++ 变换无效', 'Invalid TEASER++ transform'),
    'few_coarse_inliers': ('粗配准内点不足', 'Too few coarse inliers'),
    'coarse_rmse_exceeded': ('粗配准残差超限', 'Coarse RMSE exceeds threshold'),
    'degenerate_coarse_inliers': ('粗配准内点退化', 'Degenerate coarse inliers'),
}
DECISION = re.compile(r'^Query (\d+) <- (\d+) (\S+).*\bgraph=(selected|not_selected)\b')
ANSI = re.compile(r'\x1b\[[0-9;]*m')


@dataclass
class LogEntry:
    raw: str
    kind: str = 'info'
    query: int | None = None
    history: int | None = None
    reason: str = ''

    def text(self, language):
        if self.query is None:
            return self.raw
        zh = language == 'zh'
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
        self.final_new = self.final_total = None

    def append(self, line):
        line = ANSI.sub('', line).strip()
        if not line:
            return
        match = DECISION.match(line)
        if match:
            query, history, reason, graph = match.groups()
            # A selected graph edge must also have passed geometric registration.
            accepted = reason == 'accepted' and graph == 'selected'
            entry = LogEntry(line, 'accepted' if accepted else 'rejected', int(query), int(history), reason)
            self.decisions[(entry.history, entry.query)] = accepted
        else:
            entry = LogEntry(line)
        self.entries.append(entry)

    @property
    def accepted(self):
        return sum(self.decisions.values())

    @property
    def rejected(self):
        return len(self.decisions) - self.accepted

    def finalize(self, report):
        self.final_new = int(report['new_final_selected_loops'])
        self.final_total = int(report['final_active_loops'])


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
