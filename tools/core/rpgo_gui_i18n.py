"""Small, live UI translator; backend identifiers and logs stay unchanged."""
from pathlib import Path
import re


ZH = {
    'Enable PCM': '启用 PCM 筛选',
    'Interaction LOD (full when idle)': '交互 LOD（静止恢复全量）',
    'Hide log [-]': '收起日志 [-]', 'Show log [+]': '展开日志 [+]',
    'Optimization log (newest first)': '优化日志（最新记录在上）',
    'Offline RPGO': '离线 RPGO',
    'Hide settings [-]': '收起设置 [-]', 'Show settings [+]': '展开设置 [+]',
    'Session directory': 'Session 目录', 'Load': '加载', 'Browse': '浏览',
    'Navigate': '导航', 'Box Add': '框选添加', 'Box Remove': '框选移除', 'Box Replace': '框选替换',
    'Drag left to box-select; Shift+drag adds.': '左键拖动框选；Shift+拖动添加。',
    'Run selected': '运行补检', 'Cancel': '取消', 'Open result folder': '打开结果目录',
    'Choose a Session to begin.': '请选择 Session 开始。',
    'No correction run yet.': '尚未运行校正。', 'Selection': '位姿选择',
    'Selected IDs are queries. History stays global.': '所选帧用于补检，候选检索覆盖全局历史。',
    'Orange spheres = selected. Top [T] helps.': '橙红色球表示选中；按 T 切换俯视。',
    'Clear': '清空', 'Undo': '撤销', 'All': '全选', 'From ID': '起始帧号', 'To ID': '结束帧号',
    'Box selection only within ID range': '框选仅限指定帧号范围', 'Add ID range': '添加帧号范围',
    'IDs: none': '帧号：无', 'Registration': '配准算法', 'Algorithm': '算法', 'Device': '计算设备',
    'Descriptor': '描述子', 'Graph solver': '图优化求解器', 'Coarse registration': '粗配准方法',
    'Coarse quality': '粗配准质量', 'KISS voxel (m)': 'KISS-Matcher 体素 (m)',
    'History window': '历史窗口', 'CPU threads': 'CPU 线程数', 'Input voxel (m)': '输入体素 (m)',
    'Query budget (ms)': '单帧时间预算 (ms)', 'Top K candidates': '候选数量 Top K',
    'Quality / GICP': '质量检查 / GICP', 'Submap overlap >': '子图重叠率 >',
    'Current overlap >': '当前帧重叠率 >', 'Inlier MSE < (m2)': '内点均方误差 < (m²)',
    'Quality NN radius (m)': '质量检查近邻半径 (m)', 'Fine correction (m)': '精配准平移上限 (m)',
    'Fine rotation (deg)': '精配准旋转上限 (度)', 'Minimum inliers': '最少内点数',
    'Min. information ratio': '最小信息比', 'GICP NN distance (m)': 'GICP 对应距离 (m)',
    'GICP iterations': 'GICP 迭代次数', 'Covariance neighbors': '协方差近邻数',
    'Submaps': '子图', 'Maximum frames': '最大帧数', 'Maximum time (s)': '最大时长 (s)',
    'Maximum travel (m)': '最大行驶距离 (m)', 'Source point cap': '源点云数量上限',
    'Target point cap': '目标点云数量上限', 'Retrieval / PCM': '候选检索 / PCM',
    'Optimized pose radius (m)': '优化轨迹检索半径 (m)', 'Time separation (s)': '最小时间间隔 (s)',
    'Loop cooldown (frames)': '回环冷却间隔 (帧)', 'PCM loop threshold': 'PCM 回环阈值',
    'PCM odom (-1 off)': 'PCM 里程计阈值 (-1 关闭)', 'SOLiD similarity >=': 'SOLiD 相似度 ≥',
    'SOLiD shortlist': 'SOLiD 初筛数量', 'SC distance <': 'SC 描述子距离 <', 'SC shortlist': 'SC 初筛数量',
    'Normal radius (m)': '法线估计半径 (m)', 'FPFH radius (m)': 'FPFH 特征半径 (m)',
    'FPFH matching': 'FPFH 匹配方式', 'FPFH distance ratio': 'FPFH 距离比阈值',
    'Correspondence cap': '对应点数量上限', 'Noise bound (m)': '噪声边界 (m)',
    'Exact clique': '精确最大团', 'Clique budget (s)': '最大团时间预算 (s)', 'Clique threads': '最大团线程数',
    'Coarse radius (m)': '粗配准残差半径 (m)', 'Coarse min. inliers': '粗配准最少内点数',
    'Coarse inlier ratio': '粗配准最小内点率', 'Coarse RMSE (m)': '粗配准最大 RMSE (m)',
    'Input / output': '输入 / 输出', 'Sensor-to-body adapter YAML:': '传感器到机体的适配配置 YAML：',
    'Choose adapter YAML': '选择适配 YAML', 'Choose adapter': '选择适配配置',
    'Output root (per-round logs):': '输出根目录（每轮日志）：',
    'Choose output root': '选择输出根目录', 'Load full cloud (no display sampling)': '加载全量点云（显示不降采样）',
    'Load full corrected map': '显示全量校正地图',
    'Export full corrected map': '导出校正地图', 'Show corrected result when complete': '完成后自动显示校正结果',
    'Export voxel (m; 0 = all)': '导出体素 (m；0 为全量)', 'View / comparison': '显示 / 对比',
    'Original': '校正前', 'Corrected': '校正后', 'Progress log': '运行日志', 'No job yet.': '尚未运行任务。',
    'Renderer': '渲染后端',
    'Iridescence requires pyridescence.': '使用 Iridescence 需要安装 pyridescence。',
    'Iridescence renderer stopped. See the terminal for details.': 'Iridescence 渲染已停止，详情见终端。',
    'Open last run folder': '打开上次运行目录', 'Map & trajectory': '地图与轨迹',
    'Point cloud': '点云', 'Pose spheres': '位姿圆球', 'Trajectory': '轨迹', 'Pose numbers': '位姿序号',
    'Numbers declutter as you zoom.': '序号随缩放自动避让。', 'Sphere radius (m)': '圆球半径 (m)',
    'Number every N': '序号显示间隔', 'Reset [R]': '重置视角 [R]', 'Top [T]': '俯视 [T]',
    'Intensity [I]': '强度着色 [I]', 'Height [H]': '高度着色 [H]', 'Focus pose ID': '定位到帧号',
    'No poses found. Use --poses FILE.': '未找到位姿，可使用 --poses FILE 指定。',
    'Loading Session and full map...': '正在加载 Session 与全量地图…',
    'Build the latest rpgo_session_recheck first.': '请先编译最新的 rpgo_session_recheck。',
    'Restoring graph and checking selected queries...': '正在恢复位姿图并补检所选帧…',
    'Cancelling correction...': '正在取消补检…',
    'Map loading cancelled.': '已取消地图加载。', 'Exporting full corrected map...': '正在导出校正地图…',
    'Correction cancelled. Previous result retained.': '补检已取消，保留已有结果。',
    'Saving reusable Session...': '正在保存可复用的 Session…',
    'Correction completed.': '校正完成。', 'From ID must not exceed To ID.': '起始帧号不能大于结束帧号。',
    'Load a Session and build the current offline backend first.': '请先加载 Session 并编译最新离线后端。',
    'Backend did not finalize its result.': '后端未生成完整结果。', 'OK': '确定',
    'Choose Session directory': '选择 Session 目录', 'YAML files': 'YAML 文件',
}

ZH.update({
    'Show point cloud': '显示点云', 'Load full map for comparison': '对比时显示全量地图',
    'Loading Session and point cloud...': '正在加载 Session 和点云…',
    'No Session': '未加载会话', 'Session loaded': '已加载会话', 'Checking Session': '正在补检',
    'Correction complete': '补检完成', 'Top view': '俯视', 'Orbit view': '三维', 'Reset view': '重置',
    'Result folder': '结果目录', 'Diagnostics': '补检诊断', 'New loops': '新增回环',
    'Active loops': '有效回环', 'Rejected candidates': '拒绝候选', 'Show details [+]': '展开诊断与日志 [+]',
    'Hide details [-]': '收起诊断与日志 [-]', 'Reproduction command': '复现命令',
    'Select the command and copy with Ctrl+C.': '选中命令后按 Ctrl+C 复制。',
    'Label selected poses only': '仅显示选中帧号', 'Close': '关闭',
})

PROGRESS_STAGES = {
    'Preparing graph': '准备位姿图', '1 / 2 Registration': '阶段 1 / 2 · 配准',
    '2 / 2 Graph optimization': '阶段 2 / 2 · 图优化',
    'Finalizing graph result': '汇总优化结果', 'Exporting map': '导出地图',
    'Saving result': '保存结果', 'Complete': '完成', 'Cancelled': '已取消', 'Failed': '失败',
}

KPI_FONT_ID = 0

PATTERNS = [
    (r'Session loaded · (.*) frames', r'已加载 · \g<1> 帧'),
    (r'Checked (.*) / (.*) frames', r'已处理 \g<1> / \g<2> 帧'),
    (r'Checking frame (.*) / (.*)', r'正在检查第 \g<1> / \g<2> 帧'),
    (r'LOD: interactive (.*) / (.*)', r'LOD：交互 \1 / \2'),
    (r'LOD: full (.*) points', r'LOD：全量 \1 个点'),
    (r'Selected: (.*) query poses', r'已选择：\1 个补检位姿'),
    (r'Cloud: (.*) points', r'点云：\1 个点'),
    (r'Poses: (.*) \(IDs start at 0\)', r'位姿：\1 个（帧号从 0 开始）'),
    (r'Frame: (.*)', r'坐标系：\1'), (r'Point size: (.*) px', r'点尺寸：\1 px'),
    (r'Opacity \(alpha\): (.*)', r'不透明度 (alpha)：\1'),
    (r'Loaded (.*) poses, (.*) points\.', r'已加载 \1 个位姿，\2 个点。'),
    (r'Building comparison preview: (.*)', r'正在生成对比预览：\1'),
    (r'Building full map: (.*)', r'正在构建全量地图：\1'),
    (r'Loading Original\.\.\.', r'正在加载校正前地图…'),
    (r'Loading Corrected\.\.\.', r'正在加载校正后地图…'),
    (r'Original: (.*) points', r'校正前：\1 个点'),
    (r'Corrected: (.*) points', r'校正后：\1 个点'),
    (r'Query (.*)', r'补检帧 \1'),
    (r'Result: (.*) new / (.*) active loops', r'结果：新增 \1 条 / 有效 \2 条回环'),
    (r'IDs: (.*)', r'帧号：\1'), (r'Output: (.*)', r'输出：\1'),
    (r'Backend failed\. See (.*)', r'后端运行失败，请查看 \1'),
]


class Translator:
    def __init__(self, language='zh'):
        self.language = language
        self.bindings = {}

    def text(self, source):
        if self.language == 'en':
            return source
        stage, sep, percent = source.rpartition(' · ')
        if sep and stage in PROGRESS_STAGES and percent.endswith('%'):
            return f'{PROGRESS_STAGES[stage]} · {percent}'
        if source in ZH:
            return ZH[source]
        if source.startswith('Error: '):
            return '错误：' + self.text(source[7:])
        for pattern, replacement in PATTERNS:
            if re.fullmatch(pattern, source):
                return re.sub(pattern, replacement, source)
        return source

    def apply(self, roots, skip=()):
        """Track English sources separately so switching languages is reversible."""
        from open3d.visualization import gui
        changed = False
        def visit(widget):
            nonlocal changed
            if widget in skip:
                return
            if isinstance(widget, gui.CollapsableVert):
                current, setter = widget.get_text(), widget.set_text
            elif isinstance(widget, (gui.Label, gui.Button)):
                current = widget.text
                setter = lambda value: setattr(widget, 'text', value)
            else:
                current = None
            if current is not None:
                source, previous = self.bindings.get(widget, (current, None))
                if current != previous:
                    source = current
                value = self.text(source)
                if current != value:
                    setter(value); changed = True
                self.bindings[widget] = (source, value)
            for child in widget.get_children():
                visit(child)
        for root in roots:
            visit(root)
        return changed


def configure_font(app):
    """Use full Chinese coverage, including technical terms such as 帧 and 阈."""
    from open3d.visualization import gui
    candidates = [Path('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'),
                  Path('/usr/share/fonts/truetype/arphic/uming.ttc')]
    font = next((p for p in candidates if p.is_file()), None)
    if font is None:
        raise RuntimeError('Chinese font missing. Install fonts-noto-cjk (sudo apt install fonts-noto-cjk).')
    description = gui.FontDescription()
    description.add_typeface_for_language(str(font), 'zh_all')
    app.set_font(gui.Application.DEFAULT_FONT_ID, description)
    global KPI_FONT_ID
    mono = Path('/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf')
    KPI_FONT_ID = app.add_font(gui.FontDescription(str(mono if mono.is_file() else font), point_size=23))
