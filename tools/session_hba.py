#!/usr/bin/env python3
"""Prepare a sensor-local RPGO session for HBA and rebuild its optimized map."""
import argparse
import json
from pathlib import Path
import shutil
import tempfile

import numpy as np
from scipy.spatial.transform import Rotation
import yaml


def prepare(session, output):
    session, output = session.resolve(), output.absolute()
    if output.exists() or output.is_symlink():
        raise ValueError(f'Use a new HBA working directory: {output}')
    manifest = yaml.safe_load((session / 'session.yaml').read_text())
    if manifest.get('scan_frame') != 'sensor' or manifest.get('pose_convention') != 'parent_from_sensor':
        raise ValueError('Expected sensor-local scans and parent_from_sensor RPGO poses')
    poses = np.loadtxt(session / 'optimized_poses.txt', ndmin=2)
    stamps = np.loadtxt(session / 'times.txt', ndmin=1)
    count = int(manifest['keyframes'])
    if (poses.shape != (count, 12) or stamps.shape != (count,)
            or not np.isfinite(poses).all() or not np.isfinite(stamps).all()):
        raise ValueError('Session pose/timestamp count or pose values are invalid')
    matrices = poses.reshape(-1, 3, 4)
    rotations = matrices[:, :, :3]
    error = np.linalg.norm(rotations.transpose(0, 2, 1) @ rotations - np.eye(3), axis=(1, 2))
    if np.any(error > 1e-5) or np.any(np.abs(np.linalg.det(rotations) - 1) > 1e-5):
        raise ValueError('Invalid session rotation matrix')
    for index in range(count):
        if not (session / 'Scans' / f'{index:06d}.pcd').is_file():
            raise FileNotFoundError(f'Missing local scan {index}')
    q = Rotation.from_matrix(rotations).as_quat()  # x y z w -> HBA w x y z
    rows = np.column_stack([matrices[:, :, 3], q[:, [3, 0, 1, 2]]])
    anchor = np.eye(4)
    anchor[:3, :] = matrices[0]
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix=f'.{output.name}-', dir=output.parent) as directory:
        stage = Path(directory)
        (stage / 'pcd').symlink_to(session / 'Scans', target_is_directory=True)
        np.savetxt(stage / 'pose.json', rows, fmt='%.17g')
        shutil.copy2(stage / 'pose.json', stage / 'pose_initial.json')
        shutil.copy2(session / 'times.txt', stage / 'times.txt')
        (stage / 'hba_input.json').write_text(json.dumps({
            'session': str(session), 'keyframes': count, 'pcd_name_fill_num': 6,
            'map_from_first_sensor': anchor.tolist(),
            'pose_format': 'tx ty tz qw qx qy qz',
            'hba_output_gauge': 'first_sensor'}, indent=2))
        if output.exists() or output.is_symlink():
            raise ValueError(f'Output already exists: {output}')
        stage.rename(output)
    print(f'Prepared {count} frames: {output}', flush=True)
    print('PCDs linked from the session; working pose.json and pose_initial.json created.', flush=True)


def read_hba_poses(path, count):
    rows = np.loadtxt(path, ndmin=2)
    if rows.shape != (count, 7) or not np.isfinite(rows).all():
        raise ValueError(f'Expected {count} finite HBA poses: {path}')
    matrices = np.tile(np.eye(4), (count, 1, 1))
    matrices[:, :3, 3] = rows[:, :3]
    matrices[:, :3, :3] = Rotation.from_quat(rows[:, [4, 5, 6, 3]]).as_matrix()
    return matrices


def export_map(data, output, voxel):
    import open3d as o3d
    data, output = data.resolve(), output.absolute()
    if output.exists():
        raise ValueError(f'Use a new output PCD: {output}')
    metadata = json.loads((data / 'hba_input.json').read_text())
    count = metadata['keyframes']
    relative = read_hba_poses(data / 'pose.json', count)
    if not np.allclose(relative[0], np.eye(4), atol=1e-5):
        raise ValueError('HBA pose.json must be relative to its first sensor; run HBA before exporting')
    poses = np.asarray(metadata['map_from_first_sensor']) @ relative
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='.hba-map-', dir=output.parent) as directory:
        stage = Path(directory)
        raw = stage / 'all_points.pcd'
        with raw.open('wb+') as stream:
            stream.write(b'# HBA optimized map: frame_id=map\nVERSION 0.7\nFIELDS x y z intensity\n'
                b'SIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH ')
            width_offset = stream.tell(); stream.write(b'0'.rjust(20))
            stream.write(b'\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS ')
            count_offset = stream.tell(); stream.write(b'0'.rjust(20))
            stream.write(b'\nDATA binary\n')
            total = 0
            for index, pose in enumerate(poses):
                cloud = o3d.t.io.read_point_cloud(str(data / 'pcd' / f'{index:06d}.pcd'))
                xyz = cloud.point.positions.numpy()
                finite = np.isfinite(xyz).all(axis=1)
                xyz = xyz[finite] @ pose[:3, :3].T + pose[:3, 3]
                values = np.zeros((len(xyz), 4), dtype='<f4')
                values[:, :3] = xyz
                if 'intensity' in cloud.point:
                    values[:, 3] = np.nan_to_num(cloud.point.intensity.numpy().reshape(-1)[finite])
                stream.write(values.tobytes()); total += len(values)
                if index % 500 == 0:
                    print(f'Rebuilding {index + 1}/{count}: {total:,} points', flush=True)
            if total == 0:
                raise ValueError('No finite map points')
            for offset in [width_offset, count_offset]:
                stream.seek(offset); stream.write(str(total).encode().rjust(20))
        if voxel > 0:
            cloud = o3d.t.io.read_point_cloud(str(raw)).voxel_down_sample(voxel)
            destination = stage / 'voxel_map.pcd'
            if not o3d.t.io.write_point_cloud(str(destination), cloud, write_ascii=False, compressed=False):
                raise RuntimeError('Failed to write the optimized map')
            points = int(cloud.point.positions.shape[0])
        else:
            destination, points = raw, total
        if output.exists():
            raise ValueError(f'Output already exists: {output}')
        destination.rename(output)
    np.savetxt(data / 'hba_optimized_poses_map.txt', poses[:, :3, :].reshape(-1, 12), fmt='%.17g')
    print(f'Saved {points:,} points in the original map frame: {output}', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest='command', required=True)
    preparation = commands.add_parser('prepare')
    preparation.add_argument('session', type=Path)
    preparation.add_argument('output', type=Path)
    export = commands.add_parser('export')
    export.add_argument('data', type=Path)
    export.add_argument('--output', type=Path, required=True)
    export.add_argument('--voxel', type=float, default=0.2)
    args = parser.parse_args()
    if args.command == 'prepare':
        prepare(args.session, args.output)
    else:
        if not np.isfinite(args.voxel) or args.voxel < 0:
            parser.error('voxel must be nonnegative')
        export_map(args.data, args.output, args.voxel)


if __name__ == '__main__':
    main()
