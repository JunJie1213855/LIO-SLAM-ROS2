#!/usr/bin/env python3
"""Open an entire saved PCD in Open3D with intensity colors and a fitted camera.

Displays all finite points by default, without voxel sampling or a point limit.
Optional sampling creates an intensity-preserving cache; the original PCD is not modified.
Open3D renders a static cloud without ROS. RViz remains available via --viewer.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import numpy as np
import yaml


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


def show_open3d(cloud, channels, args):
    import open3d as o3d
    viewer = o3d.visualization.VisualizerWithKeyCallback()
    if not viewer.create_window(window_name=f'Global map | {args.pcd.name} | {len(cloud.points):,} points',
                                width=1440, height=900, visible=args.screenshot is None):
        raise RuntimeError('Cannot create Open3D window; check DISPLAY and OpenGL support')
    try:
        if not viewer.add_geometry(cloud):
            raise RuntimeError('Cannot upload the map to Open3D')
        options = viewer.get_render_option()
        options.background_color = np.zeros(3)
        options.point_size = args.point_size
        options.light_on = False

        def reset(vis, top=False):
            vis.reset_view_point(True)
            control = vis.get_view_control()
            control.set_front([0, 0, 1] if top else [0, -0.6, 0.8])
            control.set_up([0, 1, 0] if top else [0, 0, 1])
            control.set_zoom(0.65)
            return False

        def recolor(vis, mode):
            if mode in channels:
                limits = set_cloud_colors(cloud, channels, mode)
                vis.update_geometry(cloud)
                print(f'Color: {mode}, range {limits}', flush=True)
            else:
                print(f'This PCD has no {mode} field.', flush=True)
            return False

        viewer.register_key_callback(ord('R'), reset)
        viewer.register_key_callback(ord('T'), lambda vis: reset(vis, top=True))
        viewer.register_key_callback(ord('I'), lambda vis: recolor(vis, 'intensity'))
        viewer.register_key_callback(ord('H'), lambda vis: recolor(vis, 'height'))
        reset(viewer)
        if args.screenshot is not None:
            args.screenshot.parent.mkdir(parents=True, exist_ok=True)
            viewer.poll_events()
            viewer.update_renderer()
            viewer.capture_screen_image(str(args.screenshot), do_render=True)
            if not args.screenshot.is_file():
                raise RuntimeError('Open3D did not save the screenshot')
            print('Saved screenshot:', args.screenshot, flush=True)
        else:
            print('Drag: rotate; wheel: zoom; Ctrl+drag: pan; R: reset; T: top view; '
                  'I: intensity; H: height; Q: close.', flush=True)
            viewer.run()
    finally:
        viewer.destroy_window()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('pcd', type=Path)
    parser.add_argument('--viewer', choices=['open3d', 'rviz'], default='open3d')
    parser.add_argument('--color-by', choices=['intensity', 'height'], default='intensity',
                        help='Open3D scalar coloring')
    parser.add_argument('--check-only', action='store_true', help='Load the display cloud without opening a window')
    parser.add_argument('--screenshot', type=Path, help='Open3D: render one PNG and exit')
    parser.add_argument('--frame', default='map')
    parser.add_argument('--interval-ms', type=int, default=5_000)
    parser.add_argument('--point-size', type=float, default=1.0)
    parser.add_argument('--voxel-size', type=float, default=0.0,
                        help='Optional preview voxel size in metres; default 0 (full cloud)')
    parser.add_argument('--max-points', type=int, default=0,
                        help='Optional preview point limit; default 0 (unlimited)')
    args = parser.parse_args()
    if args.interval_ms <= 0 or not np.isfinite(args.point_size) or args.point_size <= 0:
        parser.error('interval-ms and point-size must be positive')
    if not np.isfinite(args.voxel_size) or args.voxel_size < 0 or args.max_points < 0:
        parser.error('voxel-size and max-points must be nonnegative')
    if args.screenshot is not None and (args.viewer != 'open3d' or args.check_only):
        parser.error('--screenshot requires --viewer open3d without --check-only')
    source = args.pcd.resolve(strict=True)
    count, lower, upper = cloud_bounds(source)
    preview, displayed_points, actual_voxel = prepare_preview(source, count, args.voxel_size, args.max_points)
    if args.viewer == 'open3d':
        cloud, channels = load_display_cloud(preview)
        limits = set_cloud_colors(cloud, channels, args.color_by)
        print(json.dumps({'viewer': 'open3d', 'source': str(source), 'points': count,
            'bounds': [lower.tolist(), upper.tolist()], 'display_source': str(preview),
            'display_points': len(cloud.points), 'preview_voxel_size': actual_voxel,
            'color_by': args.color_by, 'color_range': limits}), flush=True)
        if not args.check_only:
            desktop_environment()
            if not os.environ.get('DISPLAY'):
                raise RuntimeError('A desktop DISPLAY is required to open Open3D')
            show_open3d(cloud, channels, args)
        return
    center = (lower + upper) / 2
    distance = max(10., float(np.linalg.norm(upper - lower)) * 1.8)
    root = Path(__file__).resolve().parents[1]
    config = yaml.safe_load((root / 'src/RPGO/ros2/rviz/global_map.rviz').read_text())
    manager = config['Visualization Manager']
    manager['Global Options']['Fixed Frame'] = args.frame
    view = manager['Views']['Current']
    view['Distance'] = distance
    view['Focal Point'] = dict(zip(['X', 'Y', 'Z'], map(float, center)))
    for display in manager['Displays']:
        if display['Class'] == 'rviz_default_plugins/PointCloud2':
            display['Size (Pixels)'] = args.point_size
    output = Path(tempfile.mkdtemp(prefix='se3_global_map_'))
    configuration = output / 'map.rviz'
    configuration.write_text(yaml.safe_dump(config, sort_keys=False))
    status = {'source': str(source), 'points': count, 'bounds': [lower.tolist(), upper.tolist()],
              'display_source': str(preview), 'display_points': displayed_points,
              'preview_voxel_size': actual_voxel, 'camera_distance': distance,
              'configuration': str(configuration), 'supervisor_pid': os.getpid()}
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
        for name, command in commands:
            handle = (output / f'{name}.log').open('w'); handles.append(handle)
            process = subprocess.Popen(command, stdout=handle, stderr=subprocess.STDOUT, start_new_session=True)
            processes.append(process); status[name + '_pid'] = process.pid
        (output / 'status.json').write_text(json.dumps(status, indent=2))
        print('Status and logs:', output, flush=True)
        while not interrupted and all(p.poll() is None for p in processes):
            time.sleep(0.2)
        if processes[1].poll() not in (None, 0):
            raise RuntimeError(f'PCD publisher failed; see {output / "publisher.log"}')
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


if __name__ == '__main__':
    main()
