#!/usr/bin/env python3
"""Update Sessions and refine poses with HBA or BALM2."""

from contextlib import contextmanager
from pathlib import Path
import shutil
import subprocess
import tempfile

from ament_index_python.packages import get_package_prefix
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
import yaml

from .pcd_io import pcd_points
from .solid2ba import export_frames


def read_yaml(path):
    return yaml.safe_load(path.read_text())


def write_yaml(path, data):
    path.write_text(yaml.safe_dump(data, sort_keys=False))


@contextmanager
def new_result(output, protected):
    if output.exists() or any(path == output or path in output.parents for path in protected):
        raise ValueError(f'Choose a new output directory outside the inputs: {output}')
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='.session-map-', dir=output.parent) as temporary:
        directory = Path(temporary)
        stage = directory / 'result'
        stage.mkdir()
        yield stage
        if output.exists():
            raise ValueError(f'Output created by another run: {output}')
        stage.rename(output)
    print(f'Saved to {output}', flush=True)


def run_node(package, executable, config_file, parameters):
    write_yaml(config_file, {'/**': {'ros__parameters': parameters}})
    binary = Path(get_package_prefix(package)) / 'lib' / package / executable
    subprocess.run([str(binary), '--ros-args', '--params-file', str(config_file)], check=True)


def write_preview_status(directory, message):
    staging = directory / 'status.tmp'
    staging.write_text(message)
    staging.replace(directory / 'status.txt')


def load_poses(path, count):
    rows = np.loadtxt(path, ndmin=2)
    if rows.shape != (count, 12) or not np.isfinite(rows).all():
        raise ValueError(f'{path}: expected {count} finite KITTI poses')
    poses = np.zeros((count, 4, 4))
    poses[:, :3] = rows.reshape(-1, 3, 4)
    poses[:, 3, 3] = 1.0
    rotation = poses[:, :3, :3]
    if not np.allclose(rotation @ rotation.transpose(0, 2, 1), np.eye(3), atol=1e-4) or not np.allclose(
            np.linalg.det(rotation), 1.0, atol=1e-4):
        raise ValueError(f'{path}: pose rotations must be orthonormal')
    return poses


def write_poses(path, poses):
    np.savetxt(path, poses[:, :3].reshape(-1, 12), fmt='%.17g')


def update(args):
    from .update_backends import update_backend
    return update_backend(args)


def frames_for_ba(update_dir, pair, initial, stride, min_points):
    frames = []
    for entry, poses in zip(pair, initial):
        name, count = entry['name'], entry['keyframes']
        stamps = np.loadtxt(Path(entry['session_dir']) / 'times.txt', ndmin=1)
        if stamps.shape != (count,) or not np.isfinite(stamps).all():
            raise ValueError(f'{name}: missing or mismatched timestamps')
        scans = sorted((update_dir / entry['stable_frames']).glob('*.pcd'),
                       key=lambda path: int(path.stem))
        scans = [scan for scan in scans if pcd_points(scan) >= min_points]
        ids = [int(path.stem) for path in scans]
        if not ids or len(set(ids)) != len(ids) or ids[0] < 0 or ids[-1] >= count:
            raise ValueError(f'{name}: missing stable frames or invalid frame IDs')
        for scan in scans[::stride]:
            i = int(scan.stem)
            frames.append((float(stamps[i]), name, i, scan, poses[i, :3, 3],
                           Rotation.from_matrix(poses[i, :3, :3])))
    return frames


def run_ba(args, work, frames, config_file, preview=None):
    export_frames(frames, work, args.method)
    if args.method == 'hba':
        required = 10
        for _ in range(args.hba_layers - 1):
            # HBA uses windows of ten frames with a five-frame step.
            required = 10 + 5 * (required - 2) + 1
        if len(frames) < required:
            raise ValueError(f'HBA with {args.hba_layers} layers needs at least {required} stable frames; '
                             f'only {len(frames)} selected')
        hba = work / 'hba'
        run_node('hba', 'hba', config_file, dict(data_path=str(hba), pcd_name_fill_num=6,
                                                total_layer_num=args.hba_layers, thread_num=args.threads))
        rows = np.loadtxt(hba / 'pose.json', ndmin=2)
        if rows.shape != (len(frames), 7) or not np.isfinite(rows).all():
            raise ValueError('Invalid HBA pose output')
        result = np.tile(np.eye(4), (len(frames), 1, 1))
        result[:, :3, 3] = rows[:, :3]
        result[:, :3, :3] = Rotation.from_quat(rows[:, [4, 5, 6, 3]]).as_matrix()
        # HBA writes poses relative to its first frame. Restore the map gauge.
        anchor = np.eye(4)
        anchor[:3, :3] = frames[0][5].as_matrix()
        anchor[:3, 3] = frames[0][4]
        return anchor @ result

    output = work / 'optimized.txt'
    parameters = dict(
        file_path=str(work / 'balm'), output_poses=str(output), voxel_size=args.voxel,
        interactive=False, keep_alive=False)
    if preview is not None:
        parameters['preview_poses'] = str(preview / 'current.txt')
    run_node('balm2', 'benchmark_realworld', config_file, parameters)
    return load_poses(output, len(frames))


def propagate_corrections(initial, ids, refined):
    # Transfer corrections to frames without stable points (or skipped by
    # stride) in each session's own frame order, without mixing timestamps.
    delta = refined @ np.linalg.inv(initial[ids])
    indices = np.clip(np.arange(len(initial)), ids[0], ids[-1])
    result = np.tile(np.eye(4), (len(initial), 1, 1))
    result[:, :3, 3] = np.column_stack(
        [np.interp(indices, ids, delta[:, j, 3]) for j in range(3)])
    rotation = Rotation.from_matrix(delta[:, :3, :3])
    result[:, :3, :3] = rotation[0].as_matrix() if len(ids) == 1 else Slerp(ids, rotation)(indices).as_matrix()
    return result @ initial


def refine(args, preview=None):
    source = args.update.resolve()
    data = read_yaml(source)
    if data['version'] != 1:
        raise ValueError('Expected version 1 update manifest')
    pair = data['sessions']
    initial = [load_poses(source.parent / entry['poses'], entry['keyframes']) for entry in pair]
    frames = frames_for_ba(source.parent, pair, initial, args.stride, args.min_points)
    output = args.output.resolve()
    with new_result(
            output, [source.parent, *(Path(row['session_dir']) for row in pair)]) as stage:
        if preview is not None:
            preview_poses = np.tile(np.eye(4), (len(frames), 1, 1))
            for matrix, frame in zip(preview_poses, frames):
                matrix[:3, :3], matrix[:3, 3] = frame[5].as_matrix(), frame[4]
            write_poses(preview / 'initial.txt', preview_poses)
            write_yaml(preview / 'preview.tmp', dict(frames=[
                dict(session=frame[1], scan=str(frame[3])) for frame in frames]))
            (preview / 'preview.tmp').replace(preview / 'preview.yaml')
        work = stage.parent / 'ba_input'
        optimized = run_ba(args, work, frames, stage.parent / 'ba.yaml', preview)
        if preview is not None:
            write_preview_status(preview, 'Rebuilding final map')
        (stage / 'poses').mkdir()
        trajectories = []
        for entry, original in zip(pair, initial):
            name = entry['name']
            selected = [i for i, frame in enumerate(frames) if frame[1] == name]
            ids = [frames[i][2] for i in selected]
            full_poses = propagate_corrections(original, ids, optimized[selected])
            destination = stage / 'poses' / f'{name}.txt'
            write_poses(destination, full_poses)
            trajectories.append(destination)
        shutil.copyfile(work / 'frame_manifest.json', stage / 'frame_manifest.json')
        # Rebuild all exported static observations, including frames skipped by BA stride.
        from .layout import make_map
        scans, poses = [], []
        for entry, track in zip(pair, trajectories):
            full = load_poses(track, entry['keyframes'])
            for scan in sorted((source.parent / entry['stable_frames']).glob('*.pcd')):
                scans.append(scan)
                poses.append(full[int(scan.stem), :3])
        make_map(stage / 'final_map.pcd', scans, np.asarray(poses), .05)
        write_yaml(stage / 'ba.yaml', dict(version=1, method=args.method, update=str(source),
                                          optimized_frames=len(frames), stride=args.stride,
                                          min_points=args.min_points))
