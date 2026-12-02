#!/usr/bin/env python3
"""Update a pair of aligned sessions with Removert, then refine poses with HBA or BALM2."""

import argparse
from contextlib import contextmanager
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
import yaml

from pcd_io import pcd_points
from solid2ba import export_frames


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


def open_viewer(script, option, output):
    viewer = Path(__file__).resolve().with_name(script)
    result = subprocess.run([sys.executable, str(viewer), option, str(output)])
    if result.returncode:
        raise RuntimeError(f'Result saved to {output}; viewer exited with status {result.returncode}')


def write_preview_status(directory, message):
    staging = directory / 'status.tmp'
    staging.write_text(message)
    staging.replace(directory / 'status.txt')


@contextmanager
def ba_preview(mode, frames, output):
    if mode != 'live':
        yield None
        return
    with tempfile.TemporaryDirectory(prefix='ba-preview-') as temporary:
        directory = Path(temporary)
        initial = np.tile(np.eye(4), (len(frames), 1, 1))
        for matrix, frame in zip(initial, frames):
            matrix[:3, :3], matrix[:3, 3] = frame[5].as_matrix(), frame[4]
        write_poses(directory / 'initial.txt', initial)
        write_yaml(directory / 'preview.yaml', dict(frames=[
            dict(session=frame[1], scan=str(frame[3])) for frame in frames]))
        write_preview_status(directory, 'Starting BALM2')
        viewer = Path(__file__).resolve().with_name('view_ba.py')
        process = subprocess.Popen([sys.executable, str(viewer), '--live', str(directory)])
        try:
            yield directory
            write_preview_status(directory, 'Complete. Final map saved.')
            if process.wait():
                raise RuntimeError(f'Result saved to {output}; live viewer failed')
        finally:
            if process.poll() is None:
                process.terminate()
                process.wait()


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


def run_removert(parameters, pair, poses, output, config_file, export_stable):
    central, query = pair
    run_node('removert', 'removert_removert', config_file, {
        **parameters,
        'isScanFileKITTIFormat': False,
        'ExtrinsicLiDARtoPoseBase': np.eye(4).ravel().tolist(),
        'central_sess_scan_dir': str(Path(central['session_dir']) / 'Scans'),
        'query_sess_scan_dir': str(Path(query['session_dir']) / 'Scans'),
        'central_sess_pose_path': str(poses[0]),
        'query_sess_pose_path': str(poses[1]),
        'save_pcd_directory': str(output),
        'export_stable_frames': export_stable,
        'exit_after_save': True,
    })
    if pcd_points(output / 'updated_map.pcd') < 1:
        raise ValueError('Removert produced an empty updated map')


def update(args):
    source = args.alignment.resolve()
    data = read_yaml(source)
    if (data['version'], data['pose_convention']) != (1, 'map_from_sensor'):
        raise ValueError('Expected a version 1 alignment manifest with map_from_sensor poses')
    names = list(data['sessions'])
    central = data['reference_session']
    queries = [name for name in names if name != central]
    query = args.query or (queries[0] if len(queries) == 1 else None)
    if query not in queries:
        raise ValueError('Removert needs one query session; select it with --query')
    pair = [{**data['sessions'][name], 'name': name, 'role': role}
            for name, role in zip((central, query), ('central', 'query'))]
    for entry in pair:
        if not entry['aligned']:
            raise ValueError(f'{entry["name"]}: alignment is missing valid cross-session constraints')
        session = Path(entry['session_dir'])
        if (session / 'session.incomplete').exists():
            raise ValueError(f'Incomplete input session: {session}')

    params_file = args.params_file or Path(get_package_share_directory('removert')) / 'config/params_ltmapper.yaml'
    parameters = read_yaml(params_file)['/**']['ros__parameters']
    # The packaged values are template paths and a sample frame range.
    if args.params_file is None:
        parameters.update(start_idx=0, end_idx=pair[0]['keyframes'] - 1, num_omp_cores=4)
    else:
        parameters.setdefault('start_idx', 0)
        parameters.setdefault('end_idx', pair[0]['keyframes'] - 1)
    output = args.output.resolve()
    with new_result(output, [source.parent, *(Path(row['session_dir']) for row in pair)]) as stage:
        (stage / 'poses').mkdir()
        trajectories = []
        for entry in pair:
            original = source.parent / entry['poses']
            poses = load_poses(original, entry['keyframes'])
            entry['poses'] = f'poses/{entry["name"]}.txt'
            destination = stage / entry['poses']
            write_poses(destination, poses)
            trajectories.append(destination)
        run_removert(parameters, pair, trajectories, stage, stage.parent / 'removert.yaml', True)
        for entry in pair:
            entry['stable_frames'] = f'stable_frames/{entry["role"]}'
            entry['stable_count'] = sum(1 for _ in (stage / entry['stable_frames']).glob('*.pcd'))
            print(f'{entry["name"]}: {entry["stable_count"]} stable frames', flush=True)
        write_yaml(stage / 'update.yaml', dict(version=1, alignment=str(source), sessions=pair,
                                               removert_parameters=parameters))
    if args.view:
        open_viewer('view_removert.py', '--update', output)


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


def refine(args):
    source = args.update.resolve()
    data = read_yaml(source)
    if data['version'] != 1:
        raise ValueError('Expected version 1 update manifest')
    pair = data['sessions']
    initial = [load_poses(source.parent / entry['poses'], entry['keyframes']) for entry in pair]
    frames = frames_for_ba(source.parent, pair, initial, args.stride, args.min_points)
    output = args.output.resolve()
    with ba_preview(args.view, frames, output) as preview, new_result(
            output, [source.parent, *(Path(row['session_dir']) for row in pair)]) as stage:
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
        # Re-run change detection with the refined poses so added/removed
        # structures stay consistent with the final geometry.
        updated = stage / 'updated'
        run_removert(data['removert_parameters'], pair, trajectories, updated,
                     stage.parent / 'removert_final.yaml', False)
        (updated / 'updated_map.pcd').rename(stage / 'final_map.pcd')
        write_yaml(stage / 'ba.yaml', dict(version=1, method=args.method, update=str(source),
                                          optimized_frames=len(frames), stride=args.stride,
                                          min_points=args.min_points))
    if args.view == 'after':
        open_viewer('view_ba.py', '--ba', output)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    subcommands = parser.add_subparsers(dest='command', required=True)
    u = subcommands.add_parser('update', help='Run Removert using alignment.yaml')
    u.add_argument('--alignment', type=Path, required=True)
    u.add_argument('--query', help='Query session name; required when the alignment has several')
    u.add_argument('--params-file', type=Path, help='Override the installed Removert ROS YAML')
    u.add_argument('--output', type=Path, required=True)
    u.add_argument('--view', action='store_true', help='Open the layer viewer after saving the update')
    b = subcommands.add_parser('ba', help='Run BA using update.yaml and rebuild the updated map')
    b.add_argument('--update', type=Path, required=True)
    b.add_argument('--method', choices=['hba', 'balm2'], required=True)
    b.add_argument('--output', type=Path, required=True)
    b.add_argument('--stride', type=int, default=1)
    b.add_argument('--min-points', type=int, default=1,
                   help='Exclude stable scans with fewer original observations')
    b.add_argument('--hba-layers', type=int, default=2)
    b.add_argument('--threads', type=int, default=4)
    b.add_argument('--voxel', type=float, default=2.0, help='BALM2 association voxel size')
    b.add_argument('--view', nargs='?', const='after', choices=('live', 'after'),
                   help='View BALM2 iterations live, or compare results after saving (default when passed alone)')
    args = parser.parse_args()
    if args.command == 'ba' and (args.stride < 1 or args.min_points < 1 or
                                args.threads < 1 or args.hba_layers < 2 or
                                not np.isfinite(args.voxel) or args.voxel <= 0):
        parser.error('Invalid BA stride, layer count, thread count or voxel size')
    if args.command == 'ba' and args.view == 'live' and args.method != 'balm2':
        parser.error('--view live currently requires --method balm2; use --view after for HBA')
    try:
        (update if args.command == 'update' else refine)(args)
    except (OSError, KeyError, TypeError, ValueError, RuntimeError,
            subprocess.CalledProcessError, yaml.YAMLError) as error:
        parser.exit(1, f'Session map processing failed: {error}\n')


if __name__ == '__main__':
    main()
