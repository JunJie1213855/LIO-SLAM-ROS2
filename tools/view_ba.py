#!/usr/bin/env python3
"""Compare the maps and trajectories before and after HBA or BALM2."""

import argparse
from math import isfinite
from pathlib import Path
from time import monotonic

import numpy as np
import open3d as o3d
import yaml

from point_cloud_viewer import DisplayLayer, load_cloud, show_layers


def read_manifest(path):
    data = yaml.safe_load(path.read_text())
    if not isinstance(data, dict) or data.get('version') != 1:
        raise ValueError(f'{path}: expected a version 1 manifest')
    return data


def load_matrices(source, count):
    poses = np.loadtxt(source, ndmin=2)
    if count < 1 or poses.shape != (count, 12) or not np.isfinite(poses).all():
        raise ValueError(f'{source}: expected {count} finite KITTI poses')
    return poses.reshape(-1, 3, 4)


def trajectory(positions):
    points = o3d.utility.Vector3dVector(positions)
    if len(positions) == 1:
        return o3d.geometry.PointCloud(points)
    lines = np.column_stack((np.arange(len(positions) - 1), np.arange(1, len(positions))))
    return o3d.geometry.LineSet(points, o3d.utility.Vector2iVector(lines))


def map_layer(path, label, color, voxel, visible, required=False):
    cloud = load_cloud(path, voxel) if path.is_file() else None
    if cloud is None and required:
        raise ValueError(f'Missing or empty BA map: {path}')
    status = f'{len(cloud.points):,}' if cloud is not None else ('Empty' if path.is_file() else 'Missing')
    print(f'{label}: {status} ({path})', flush=True)
    return DisplayLayer(label, color, (cloud,) if cloud is not None else (), status, visible,
                        point_size=1.5)


def load_result(ba_manifest, update_override, voxel):
    ba_data = read_manifest(ba_manifest)
    method = {'hba': 'HBA', 'balm2': 'BALM2'}.get(ba_data.get('method'))
    if method is None:
        raise ValueError(f'{ba_manifest}: expected HBA or BALM2')
    if update_override is None:
        update = ba_manifest.parent / Path(ba_data['update']).expanduser()
        if not update.is_file():
            raise ValueError(f'Original update.yaml not found: {update}. Pass its current path with --update.')
    else:
        update = update_override
    entries = read_manifest(update)['sessions']
    if not entries:
        raise ValueError(f'{update}: no session trajectories')

    layers = [
        map_layer(update.parent / 'updated_map.pcd', 'Before map', (0.64, 0.68, 0.74), voxel, False),
        map_layer(ba_manifest.parent / 'final_map.pcd', 'After map', (0.18, 0.74, 1.0), voxel, True,
                  required=True),
    ]
    before_paths, after_paths, shifts = [], [], []
    for entry in entries:
        name, count = entry['name'], entry['keyframes']
        before = load_matrices(update.parent / entry['poses'], count)[:, :, 3]
        after = load_matrices(ba_manifest.parent / 'poses' / f'{name}.txt', count)[:, :, 3]
        before_paths.append(trajectory(before))
        after_paths.append(trajectory(after))
        shifts.append(np.linalg.norm(after - before, axis=1))
        print(f'{name}: {count} poses before and after BA', flush=True)
    status = f'{len(entries)} sessions'
    layers.extend([
        DisplayLayer('Before paths', (1.0, 0.60, 0.20), tuple(before_paths), status),
        DisplayLayer('After paths', (0.21, 1.0, 0.44), tuple(after_paths), status),
    ])
    all_shifts = np.concatenate(shifts)
    details = (
        f'{method}  /  {ba_data["optimized_frames"]:,} optimized frames',
        f'Position shift across {len(all_shifts):,} poses',
        f'Median {np.median(all_shifts):.3f} m  /  Max {all_shifts.max():.3f} m',
    )
    print('\n'.join(details), flush=True)
    return method, layers, details


def view_live(directory, voxel, check_only):
    frames = yaml.safe_load((directory / 'preview.yaml').read_text())['frames']
    count = len(frames)
    initial = load_matrices(directory / 'initial.txt', count)
    groups = {}
    for index, frame in enumerate(frames):
        groups.setdefault(frame['session'], []).append(index)
    samples = {}
    for index in np.linspace(0, count - 1, num=min(48, count), dtype=int):
        cloud = load_cloud(Path(frames[index]['scan']), voxel)
        if cloud is None:
            raise ValueError(f'Empty stable scan: {frames[index]["scan"]}')
        points = np.asarray(cloud.points)
        step = max(1, (len(points) + 1499) // 1500)
        samples[index] = points[::step].copy()

    def geometry(poses):
        points = np.concatenate([cloud @ poses[index, :, :3].T + poses[index, :, 3]
                                 for index, cloud in samples.items()])
        cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(points))
        paths = tuple(trajectory(poses[indices, :, 3]) for indices in groups.values())
        return (cloud,), paths

    cloud, paths = geometry(initial)
    current_cloud, current_paths = geometry(initial)
    point_status = f'{len(cloud[0].points):,}'
    path_status = f'{len(groups)} sessions'
    layers = [
        DisplayLayer('Initial preview', (0.64, 0.68, 0.74), cloud, point_status, False, 1.5),
        DisplayLayer('Current preview', (0.18, 0.74, 1.0), current_cloud, point_status, point_size=1.5),
        DisplayLayer('Initial paths', (1.0, 0.60, 0.20), paths, path_status),
        DisplayLayer('Current paths', (0.21, 1.0, 0.44), current_paths, path_status),
    ]
    print(f'BALM2 live preview: {count} stable poses, {len(samples)} sampled scans', flush=True)
    if check_only:
        return
    next_poll = 0.0
    last_stamp = None
    last_status = None
    snapshot = directory / 'current.txt'

    def updates():
        nonlocal next_poll, last_stamp, last_status
        now = monotonic()
        if now < next_poll:
            return None
        next_poll = now + 0.20
        status = (directory / 'status.txt').read_text().strip()
        stamp = snapshot.stat().st_mtime_ns if snapshot.exists() else None
        if stamp == last_stamp and status == last_status:
            return None
        replacements = {}
        message = status
        if stamp != last_stamp:
            with snapshot.open() as stream:
                iteration = stream.readline().removeprefix('# ').strip()
                poses = load_matrices(stream, count)
            replacements[1], replacements[3] = geometry(poses)
            if status == 'Starting BALM2':
                message = iteration
        last_stamp, last_status = stamp, status
        return message, replacements

    show_layers('BALM2 | Live iteration preview', layers,
                (f'{count:,} stable BA poses', f'{len(samples)} sampled scans for preview'), updates)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--ba', type=Path, help='BA output directory or ba.yaml')
    source.add_argument('--live', type=Path, help=argparse.SUPPRESS)
    parser.add_argument('--update', type=Path, help='Original update.yaml if it has moved')
    parser.add_argument('--voxel', type=float, default=0.10,
                        help='Display voxel size in meters (default: 0.10; 0 keeps all points)')
    parser.add_argument('--check-only', action='store_true', help='Load and report layers without a window')
    args = parser.parse_args()
    if not isfinite(args.voxel) or args.voxel < 0.0:
        parser.error('--voxel must be finite and nonnegative')
    try:
        if args.live is not None:
            view_live(args.live, args.voxel, args.check_only)
            return
        manifest = args.ba.expanduser().resolve()
        if manifest.is_dir():
            manifest = manifest / 'ba.yaml'
        update = args.update.expanduser().resolve() if args.update else None
        method, layers, details = load_result(manifest, update, args.voxel)
        if not args.check_only:
            show_layers(f'{method} | Before and after BA', layers, details)
    except (OSError, ValueError, KeyError, TypeError, RuntimeError, yaml.YAMLError) as error:
        parser.exit(1, f'Cannot view BA output: {error}\n')


if __name__ == '__main__':
    main()
