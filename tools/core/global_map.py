#!/usr/bin/env python3
"""View an entire saved PCD in Open3D, Iridescence, Rerun, or RViz.

Displays all finite points by default, without voxel sampling or a point limit.
Optional sampling creates an intensity-preserving cache; the original PCD is not modified.
The three desktop viewers share the same point loading, colors and pose reader.
An optional sibling dynamic_points.pcd is shown as a separate red layer.
RViz remains available via --viewer.
"""
import argparse
import copy
from dataclasses import dataclass
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import numpy as np
import yaml


DYNAMIC_COLOR = np.array([1.0, 0.15, 0.15])


def cloud_bounds(path):
    header = {}
    with path.open('rb') as stream:
        while True:
            line = stream.readline()
            if not line:
                raise ValueError(f'PCD header has no DATA section: {path}')
            words = line.decode('ascii').strip().split()
            if not words or words[0].startswith('#'):
                continue
            header[words[0]] = words[1:]
            if words[0] == 'DATA':
                offset = stream.tell()
                break
    count = int(header['POINTS'][0])
    if count <= 0:
        raise ValueError('The map contains no points')
    if header['DATA'][0] != 'binary':
        import open3d as o3d
        cloud = o3d.io.read_point_cloud(str(path), remove_nan_points=True, remove_infinite_points=True)
        if cloud.is_empty():
            raise ValueError('The map contains no finite points')
        return count, cloud.get_min_bound(), cloud.get_max_bound()
    fields = header['FIELDS']
    sizes = list(map(int, header['SIZE']))
    types = header['TYPE']
    counts = list(map(int, header.get('COUNT', ['1'] * len(fields))))
    kinds = {'F': 'f', 'I': 'i', 'U': 'u'}
    layout = []
    for field, size, kind, length in zip(fields, sizes, types, counts):
        scalar = f'<{kinds[kind]}{size}'
        layout.append((field, scalar) if length == 1 else (field, scalar, (length,)))
    dtype = np.dtype(layout)
    if path.stat().st_size - offset < count * dtype.itemsize:
        raise ValueError('The PCD binary payload is truncated')
    points = np.memmap(path, dtype=dtype, mode='r', offset=offset, shape=(count,))
    lower, upper = np.full(3, np.inf), np.full(3, -np.inf)
    for begin in range(0, count, 1_000_000):
        chunk = points[begin:begin + 1_000_000]
        xyz = np.column_stack([chunk[axis] for axis in ('x', 'y', 'z')])
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        if len(xyz):
            lower = np.minimum(lower, xyz.min(axis=0))
            upper = np.maximum(upper, xyz.max(axis=0))
    if not np.isfinite(lower).all():
        raise ValueError('The map contains no finite points')
    return count, lower, upper


def desktop_environment():
    """Use the desktop display when invoked from a background Codex shell."""
    if os.environ.get('DISPLAY'):
        return
    for proc in Path('/proc').iterdir():
        if not proc.name.isdigit():
            continue
        try:
            command = (proc / 'cmdline').read_bytes().replace(b'\0', b' ')
            if b'gnome-shell' not in command:
                continue
            env = dict(part.split(b'=', 1) for part in (proc / 'environ').read_bytes().split(b'\0') if b'=' in part)
            if not env.get(b'DISPLAY'):
                continue
            for key in ['DISPLAY', 'XAUTHORITY', 'XDG_RUNTIME_DIR']:
                if env.get(key.encode()):
                    os.environ[key] = env[key.encode()].decode()
            os.environ['QT_QPA_PLATFORM'] = 'xcb'
            return
        except (OSError, PermissionError):
            pass


def prepare_preview(source, count, voxel_size, max_points):
    if (max_points and count <= max_points) or (voxel_size == 0 and max_points == 0):
        return source, count, 0.0
    cache = source.parent / 'view_cache'
    cache.mkdir(exist_ok=True)
    metadata = cache / (source.stem + '_preview.json')
    stat = source.stat()
    signature = {'source': str(source), 'source_size': stat.st_size,
                 'source_mtime_ns': stat.st_mtime_ns, 'voxel_size': voxel_size,
                 'max_points': max_points}
    if metadata.exists():
        saved = json.loads(metadata.read_text())
        preview = Path(saved.get('preview', ''))
        if (all(saved.get(k) == value for k, value in signature.items()) and preview.is_file()
                and preview.stat().st_size == saved.get('preview_bytes')):
            return preview, saved['preview_points'], saved['actual_voxel_size']
    import open3d as o3d
    print(f'Preparing lightweight preview of {count:,} points...', flush=True)
    cloud = o3d.t.io.read_point_cloud(str(source))
    if cloud.is_empty():
        raise ValueError('Cannot load the map for voxel preview')
    leaf = voxel_size if voxel_size > 0 else 0.1
    while True:
        reduced = cloud.voxel_down_sample(leaf)
        points = int(reduced.point.positions.shape[0])
        if not max_points or points <= max_points:
            break
        leaf *= 1.5
    preview = cache / f'{source.stem}_voxel_{leaf:g}m.pcd'
    if not o3d.t.io.write_point_cloud(str(preview), reduced, write_ascii=False, compressed=False):
        raise RuntimeError(f'Cannot save preview: {preview}')
    saved = dict(signature, preview=str(preview), preview_points=points,
                 actual_voxel_size=leaf, preview_bytes=preview.stat().st_size)
    temporary = metadata.with_suffix('.json.tmp')
    temporary.write_text(json.dumps(saved, indent=2))
    temporary.replace(metadata)
    return preview, points, leaf


def load_display_cloud(path):
    """Keep scalar attributes until after mapping them to display RGB."""
    import open3d as o3d
    source = o3d.t.io.read_point_cloud(str(path))
    if source.is_empty():
        raise ValueError(f'Cannot load point cloud: {path}')
    xyz = source.point.positions.numpy()
    finite = np.isfinite(xyz).all(axis=1)
    positions = xyz[finite]
    if len(positions) == 0:
        raise ValueError('The map contains no finite points')
    channels = {'height': positions[:, 2].copy()}
    if 'intensity' in source.point:
        channels['intensity'] = source.point.intensity.numpy().reshape(-1)[finite].copy()
    cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(positions.astype(np.float64)))
    return cloud, channels


def find_dynamic_layer(source, explicit=None, disabled=False):
    """Resolve an optional dynamic-point layer beside the static/main map."""
    if disabled:
        return None
    if explicit is not None:
        path = explicit.expanduser().resolve(strict=True)
        if path == source.resolve():
            raise ValueError('Dynamic layer must differ from the main point cloud')
        return path
    candidate = source.with_name('dynamic_points.pcd')
    if candidate.is_file() and candidate.resolve() != source.resolve():
        return candidate.resolve()
    return None


def pcd_field_names(path):
    with path.open('rb') as stream:
        for line in stream:
            words = line.decode('ascii', errors='ignore').strip().split()
            if not words or words[0].startswith('#'):
                continue
            if words[0] == 'FIELDS':
                return words[1:]
            if words[0] == 'DATA':
                break
    return []


def scalar_colors(values):
    """Blue/cyan/green/yellow/red, with robust limits for isolated outliers."""
    finite = np.isfinite(values)
    if not finite.any():
        raise ValueError('No finite scalar values available for coloring')
    lower, upper = np.percentile(values[finite], [2, 98])
    if upper <= lower:
        lower, upper = values[finite].min(), values[finite].max()
    normalized = np.full(len(values), 0.5, dtype=np.float64)
    if upper > lower:
        normalized[finite] = np.clip((values[finite] - lower) / (upper - lower), 0, 1)
    anchors = np.array([[0.12, 0.20, 0.85], [0.0, 0.85, 1.0],
                        [0.1, 0.9, 0.3], [1.0, 0.9, 0.0], [1.0, 0.15, 0.05]])
    colors = np.column_stack([np.interp(normalized, np.linspace(0, 1, len(anchors)), anchors[:, i])
                              for i in range(3)])
    colors[~finite] = 0.4
    return colors, [float(lower), float(upper)]


def set_cloud_colors(cloud, channels, color_by):
    import open3d as o3d
    if color_by not in channels:
        raise ValueError(f'PCD has no {color_by} field; use --color-by height')
    colors, limits = scalar_colors(channels[color_by])
    cloud.colors = o3d.utility.Vector3dVector(colors)
    return limits


@dataclass(frozen=True)
class PoseTrack:
    path: Path
    matrices: np.ndarray

    @property
    def positions(self):
        return self.matrices[:, :3, 3]


def read_pose_matrices(path, pose_format='auto'):
    """Read map-from-sensor poses without guessing ambiguous quaternion order."""
    from scipy.spatial.transform import Rotation
    rows = np.loadtxt(path, ndmin=2)
    if len(rows) == 0 or not np.isfinite(rows).all():
        raise ValueError(f'Pose file must contain finite poses: {path}')
    width = rows.shape[1]
    if pose_format == 'auto':
        if width in (12, 16):
            pose_format = 'kitti'
        elif width == 8:
            pose_format = 'tum'
        else:
            raise ValueError('Cannot infer pose format; specify --pose-format kitti, tum or hba')
    matrices = np.tile(np.eye(4), (len(rows), 1, 1))
    if pose_format == 'kitti' and width in (12, 16):
        if width == 12:
            matrices[:, :3, :] = rows.reshape(-1, 3, 4)
        else:
            matrices = rows.reshape(-1, 4, 4)
            if not np.allclose(matrices[:, 3], [0, 0, 0, 1], atol=1e-6):
                raise ValueError('Invalid homogeneous pose matrix')
    elif (pose_format == 'tum' and width == 8) or (pose_format == 'hba' and width == 7):
        xyz = rows[:, 1:4] if pose_format == 'tum' else rows[:, :3]
        quaternions = rows[:, 4:8] if pose_format == 'tum' else rows[:, [4, 5, 6, 3]]
        if np.any(np.linalg.norm(quaternions, axis=1) < 1e-12):
            raise ValueError('Pose file contains a zero quaternion')
        matrices[:, :3, :3] = Rotation.from_quat(quaternions).as_matrix()
        matrices[:, :3, 3] = xyz
    else:
        raise ValueError(f'Wrong column count for {pose_format}: {width}')
    rotations = matrices[:, :3, :3]
    if (not np.allclose(rotations.transpose(0, 2, 1) @ rotations, np.eye(3), atol=1e-4)
            or not np.allclose(np.linalg.det(rotations), 1, atol=1e-4)):
        raise ValueError('Pose file contains an invalid rotation matrix')
    return matrices


def load_pose_track(source, explicit=None, pose_format='auto', disabled=False):
    if disabled:
        return None
    if explicit is not None:
        path = explicit.expanduser().resolve(strict=True)
    else:
        path = source.with_name('optimized_poses.txt')
        if not path.is_file():
            return None
    matrices = read_pose_matrices(path, pose_format)
    manifest = path.parent / 'session.yaml'
    if manifest.is_file():
        expected = yaml.safe_load(manifest.read_text()).get('keyframes')
        if expected is not None and expected != len(matrices):
            raise ValueError('Session pose count differs from session.yaml')
    return PoseTrack(path, matrices)


def show_open3d(cloud, channels, args, poses=None, dynamic_cloud=None):
    from .map_viewer_gui import show_map
    show_map(cloud, channels, args, poses, set_cloud_colors, dynamic_cloud)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pcd', type=Path)
    parser.add_argument('--viewer', choices=['open3d', 'iridescence', 'rerun', 'rviz'], default='open3d')
    parser.add_argument('--color-by', choices=['intensity', 'height'], default='intensity',
                        help='Scalar coloring for the desktop viewers')
    parser.add_argument('--dynamic-pcd', type=Path,
                        help='Optional dynamic-point layer; defaults to dynamic_points.pcd beside the main PCD')
    parser.add_argument('--no-dynamic', action='store_true',
                        help='Do not auto-load a sibling dynamic_points.pcd')
    parser.add_argument('--check-only', action='store_true', help='Load the display cloud without opening a window')
    parser.add_argument('--screenshot', type=Path, help='Open3D: render one PNG and exit')
    parser.add_argument('--frame', default='map')
    parser.add_argument('--interval-ms', type=int, default=5_000)
    parser.add_argument('--point-size', type=float, default=1.0)
    parser.add_argument('--alpha', type=float, default=1.0, help='Point-cloud opacity, from 0 to 1')
    parser.add_argument('--lod', action='store_true', help='Open3D: use a reduced display cloud while moving; restore full cloud when idle')
    parser.add_argument('--lod-max-points', type=int, default=500_000, help='Open3D interaction LOD point budget')
    parser.add_argument('--lod-idle-ms', type=float, default=300., help='Open3D: restore full display after camera is idle for this long')
    parser.add_argument('--rerun-save', type=Path, help='Rerun: save an .rrd recording instead of opening a window')
    pose_input = parser.add_mutually_exclusive_group()
    pose_input.add_argument('--poses', type=Path, help='Map-frame poses; defaults to optimized_poses.txt beside the PCD')
    pose_input.add_argument('--no-poses', action='store_true', help='Disable pose auto-detection')
    parser.add_argument('--pose-format', choices=['auto', 'kitti', 'tum', 'hba'], default='auto')
    parser.add_argument('--pose-radius', type=float, default=0.5, help='Pose sphere radius in metres')
    parser.add_argument('--label-step', type=int, default=1, help='Show every Nth pose number; spheres remain complete')
    parser.add_argument('--voxel-size', type=float, default=0.0,
                        help='Optional preview voxel size in metres; default 0 (full cloud)')
    parser.add_argument('--max-points', type=int, default=0,
                        help='Optional preview point limit; default 0 (unlimited)')
    args = parser.parse_args()
    if args.lod and args.viewer != 'open3d':
        parser.error('--lod is supported by --viewer open3d')
    if args.lod_max_points < 1 or not np.isfinite(args.lod_idle_ms) or args.lod_idle_ms <= 0:
        parser.error('LOD point budget and idle delay must be positive')
    if args.interval_ms <= 0 or not np.isfinite(args.point_size) or args.point_size <= 0:
        parser.error('interval-ms and point-size must be positive')
    if not np.isfinite(args.voxel_size) or args.voxel_size < 0 or args.max_points < 0:
        parser.error('voxel-size and max-points must be nonnegative')
    if (not np.isfinite(args.alpha) or not 0 <= args.alpha <= 1
            or not np.isfinite(args.pose_radius) or args.pose_radius <= 0 or args.label_step < 1):
        parser.error('Require 0 <= alpha <= 1, pose-radius > 0 and label-step >= 1')
    if args.screenshot is not None and (args.viewer != 'open3d' or args.check_only):
        parser.error('--screenshot requires --viewer open3d without --check-only')
    if args.rerun_save and (args.viewer != 'rerun' or args.check_only):
        parser.error('--rerun-save requires --viewer rerun without --check-only')
    if args.dynamic_pcd is not None and args.no_dynamic:
        parser.error('--dynamic-pcd and --no-dynamic are mutually exclusive')
    started = time.monotonic()
    source = args.pcd.resolve(strict=True)
    count, lower, upper = cloud_bounds(source)
    preview, displayed_points, actual_voxel = prepare_preview(source, count, args.voxel_size, args.max_points)
    dynamic_source = find_dynamic_layer(source, args.dynamic_pcd, args.no_dynamic)
    dynamic = None
    view_lower, view_upper = lower, upper
    if dynamic_source is not None:
        dynamic_count, dynamic_lower, dynamic_upper = cloud_bounds(dynamic_source)
        dynamic_preview, dynamic_displayed, dynamic_voxel = prepare_preview(
            dynamic_source, dynamic_count, args.voxel_size, args.max_points)
        dynamic = {'source': str(dynamic_source), 'points': dynamic_count,
                   'display_source': str(dynamic_preview), 'display_points': dynamic_displayed,
                   'preview_voxel_size': dynamic_voxel,
                   'bounds': [dynamic_lower.tolist(), dynamic_upper.tolist()]}
        view_lower = np.minimum(lower, dynamic_lower)
        view_upper = np.maximum(upper, dynamic_upper)
    if args.viewer != 'rviz':
        poses = load_pose_track(source, args.poses, args.pose_format, args.no_poses)
        cloud, channels = load_display_cloud(preview)
        if args.color_by == 'intensity' and 'intensity' not in channels:
            args.color_by = 'height'
        limits = set_cloud_colors(cloud, channels, args.color_by)
        dynamic_cloud = None
        if dynamic is not None:
            dynamic_cloud, _ = load_display_cloud(dynamic['display_source'])
            dynamic_cloud.paint_uniform_color(DYNAMIC_COLOR)
            dynamic['display_points'] = len(dynamic_cloud.points)
        print(json.dumps({'viewer': args.viewer, 'source': str(source), 'points': count,
            'bounds': [lower.tolist(), upper.tolist()], 'display_source': str(preview),
            'display_points': len(cloud.points), 'preview_voxel_size': actual_voxel,
            'color_by': args.color_by, 'color_range': limits, 'alpha': args.alpha,
            'pose_source': str(poses.path) if poses else None,
            'pose_count': len(poses.matrices) if poses else 0,
            'dynamic_layer': dynamic,
            'interaction_lod': args.lod,
            'load_seconds': round(time.monotonic()-started, 3)}), flush=True)
        if not args.check_only:
            desktop_environment()
            if not os.environ.get('DISPLAY') and not args.rerun_save:
                raise RuntimeError('A desktop DISPLAY is required to open the viewer')
            if args.viewer == 'open3d':
                show_open3d(cloud, channels, args, poses, dynamic_cloud)
            else:
                from . import map_viewer_iridescence, map_viewer_rerun
                backend = map_viewer_iridescence if args.viewer == 'iridescence' else map_viewer_rerun
                backend.show_map(cloud, channels, args, poses, dynamic_cloud)
        return
    center = (view_lower + view_upper) / 2
    distance = max(10., float(np.linalg.norm(view_upper - view_lower)) * 1.8)
    root = Path(__file__).resolve().parents[2]
    config = yaml.safe_load((root / 'src/RPGO/ros2/rviz/global_map.rviz').read_text())
    manager = config['Visualization Manager']
    manager['Global Options']['Fixed Frame'] = args.frame
    view = manager['Views']['Current']
    view['Distance'] = distance
    view['Focal Point'] = dict(zip(['X', 'Y', 'Z'], map(float, center)))
    static_fields = pcd_field_names(source)
    for display in manager['Displays']:
        if display['Class'] == 'rviz_default_plugins/PointCloud2':
            display['Size (Pixels)'] = args.point_size
            if 'intensity' not in static_fields:
                display['Color Transformer'] = 'FlatColor'
                display['Color'] = '200; 200; 200'
                display['Use rainbow'] = False
            if dynamic is not None:
                dynamic_display = copy.deepcopy(display)
                dynamic_display['Name'] = 'Dynamic points (red)'
                dynamic_display['Topic'] = dict(display['Topic'], Value='/saved_map_dynamic')
                dynamic_display['Color Transformer'] = 'FlatColor'
                dynamic_display['Color'] = '255; 38; 38'
                dynamic_display['Use rainbow'] = False
                dynamic_display['Enabled'] = True
                manager['Displays'].append(dynamic_display)
            break
    output = Path(tempfile.mkdtemp(prefix='se3_global_map_'))
    configuration = output / 'map.rviz'
    configuration.write_text(yaml.safe_dump(config, sort_keys=False))
    status = {'source': str(source), 'points': count, 'bounds': [lower.tolist(), upper.tolist()],
              'display_source': str(preview), 'display_points': displayed_points,
              'preview_voxel_size': actual_voxel, 'camera_distance': distance,
              'configuration': str(configuration), 'supervisor_pid': os.getpid()}
    if dynamic is not None:
        status['dynamic_layer'] = dynamic
    print(json.dumps(status, ensure_ascii=False), flush=True)
    if args.check_only:
        return
    desktop_environment()
    if not os.environ.get('DISPLAY'):
        raise RuntimeError('A desktop DISPLAY is required to open RViz')
    handles, processes = [], []
    interrupted = False

    def interrupt(signum, frame):
        nonlocal interrupted
        interrupted = True

    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    try:
        commands = [
            ('rviz', ['ros2', 'run', 'rviz2', 'rviz2', '-d', str(configuration),
                       '--ros-args', '-r', '__node:=se3_global_map_view']),
            ('publisher', ['ros2', 'run', 'pcl_ros', 'pcd_to_pointcloud', '--ros-args',
                '-r', '__node:=saved_map_publisher', '-r', 'cloud_pcd:=/saved_map',
                '-p', 'file_name:=' + str(preview), '-p', 'tf_frame:=' + args.frame,
                '-p', f'interval_ms:={args.interval_ms}']),
        ]
        if dynamic is not None:
            commands.append(('dynamic_publisher', ['ros2', 'run', 'pcl_ros', 'pcd_to_pointcloud', '--ros-args',
                '-r', '__node:=saved_map_dynamic_publisher', '-r', 'cloud_pcd:=/saved_map_dynamic',
                '-p', 'file_name:=' + dynamic['display_source'], '-p', 'tf_frame:=' + args.frame,
                '-p', f'interval_ms:={args.interval_ms}']))
        for name, command in commands:
            handle = (output / f'{name}.log').open('w'); handles.append(handle)
            process = subprocess.Popen(command, stdout=handle, stderr=subprocess.STDOUT, start_new_session=True)
            processes.append(process); status[name + '_pid'] = process.pid
        (output / 'status.json').write_text(json.dumps(status, indent=2))
        print('Status and logs:', output, flush=True)
        while not interrupted and all(p.poll() is None for p in processes):
            time.sleep(0.2)
        for (name, _), process in zip(commands, processes):
            if name != 'rviz' and process.poll() not in (None, 0):
                raise RuntimeError(f'{name} failed; see {output / (name + ".log")}')
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=20)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGTERM)
                    process.wait(timeout=10)
        for handle in handles:
            handle.close()
