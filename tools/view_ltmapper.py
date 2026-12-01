#!/usr/bin/env python3
"""View saved session alignment without running optimization or changing inputs."""

import argparse
from colorsys import hsv_to_rgb
from pathlib import Path

import numpy as np
import open3d as o3d
import yaml


COLORS = ((0.15, 0.85, 1.0), (1.0, 0.55, 0.15))


def load_session(session_dir, poses_path, name, color, voxel, stride):
    poses = np.loadtxt(poses_path, ndmin=2)
    if poses.shape[1] != 12 or not np.isfinite(poses).all():
        raise ValueError(f'{poses_path}: expected finite N x 12 KITTI poses')
    scans = sorted((session_dir / 'Scans').glob('*.pcd'), key=lambda p: int(p.stem))
    if len(scans) != len(poses) or [int(p.stem) for p in scans] != list(range(len(poses))):
        raise ValueError(f'{name}: scans must have continuous IDs 0..N-1 matching poses')
    matrices = poses.reshape(-1, 3, 4)
    positions = matrices[:, :, 3]
    cloud = o3d.geometry.PointCloud()
    for count, index in enumerate(range(0, len(scans), stride), start=1):
        frame = o3d.io.read_point_cloud(str(scans[index]))
        frame.remove_non_finite_points()
        if frame.is_empty():
            raise ValueError(f'Empty or unreadable scan: {scans[index]}')
        transform = np.eye(4)
        transform[:3] = matrices[index]
        cloud += frame.voxel_down_sample(voxel).transform(transform)
        # Bound intermediate memory when sessions contain accumulated submaps.
        if count % 10 == 0:
            cloud = cloud.voxel_down_sample(voxel)
    cloud = cloud.voxel_down_sample(voxel)
    cloud.paint_uniform_color(color)

    trajectory = o3d.geometry.LineSet()
    trajectory.points = o3d.utility.Vector3dVector(positions)
    trajectory.lines = o3d.utility.Vector2iVector(
        np.column_stack((np.arange(len(poses) - 1), np.arange(1, len(poses)))))
    trajectory.paint_uniform_color(color)
    geometries = [cloud, trajectory]
    for index in sorted({0, len(poses) - 1}):
        transform = np.eye(4)
        transform[:3] = matrices[index]
        geometries.append(o3d.geometry.TriangleMesh.create_coordinate_frame(size=1.0).transform(transform))
    print(f'{name}: {len(poses)} poses, {len(cloud.points)} display points', flush=True)
    return geometries


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--config', type=Path, help='Legacy LT-SLAM ROS 2 parameter YAML')
    source.add_argument('--alignment', type=Path, help='SessionAlign alignment.yaml')
    parser.add_argument('--voxel', type=float, default=0.2, help='Display voxel size in metres')
    parser.add_argument('--stride', type=int, default=1, help='Load every Nth scan; keep full trajectories')
    parser.add_argument('--check-only', action='store_true', help='Load geometry without opening a window')
    args = parser.parse_args()
    if not np.isfinite(args.voxel) or args.voxel <= 0 or args.stride < 1:
        parser.error('--voxel must be positive and finite; --stride must be at least 1')
    try:
        sessions = []
        if args.alignment is not None:
            manifest = args.alignment.expanduser().resolve()
            data = yaml.safe_load(manifest.read_text())
            for name, entry in data['sessions'].items():
                if entry['aligned']:
                    sessions.append((name, Path(entry['session_dir']), manifest.parent / entry['poses']))
                else:
                    print(f'Skipping unaligned session: {name}', flush=True)
        else:
            params = yaml.safe_load(args.config.expanduser().read_text())['/**']['ros__parameters']
            root = Path(params['sessions_dir']).expanduser()
            aligned = Path(params['save_directory']).expanduser()
            sessions = [(name, root / name, aligned / f'{name}_central_aft_intersession_loops.txt')
                        for name in (params['central_sess_name'], params['query_sess_name'])]
        if not sessions:
            raise ValueError('No aligned sessions to display')
        geometries = []
        for i, (name, folder, poses) in enumerate(sessions):
            if i < len(COLORS):
                color = COLORS[i]
            else:
                color = hsv_to_rgb((i * 0.618033988749895) % 1.0, 0.65, 1.0)
            geometries.extend(load_session(folder, poses, name, color, args.voxel, args.stride))
        if args.check_only:
            return
        viewer = o3d.visualization.Visualizer()
        if not viewer.create_window(window_name='Session alignment (central: cyan, first query: orange)', width=1440, height=900):
            raise RuntimeError('Cannot create Open3D window; check the desktop/display environment')
        try:
            for geometry in geometries:
                viewer.add_geometry(geometry)
            options = viewer.get_render_option()
            options.background_color = np.zeros(3)
            options.point_size = 1.0
            options.line_width = 1.0
            options.light_on = False
            viewer.reset_view_point(True)
            print('Drag: rotate; wheel: zoom; Ctrl+drag: pan; Q: close. RGB axes mark session starts/ends.', flush=True)
            viewer.run()
        finally:
            viewer.destroy_window()
    except (OSError, ValueError, KeyError, TypeError, RuntimeError, yaml.YAMLError) as error:
        raise SystemExit(f'Cannot view alignment: {error}') from error


if __name__ == '__main__':
    main()
