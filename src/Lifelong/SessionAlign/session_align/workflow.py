#!/usr/bin/env python3
"""Update a pair of aligned sessions with Removert, then refine poses with HBA or BALM2."""

from contextlib import contextmanager
from pathlib import Path
import shutil
import subprocess
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import numpy as np
from scipy.spatial.transform import Rotation, Slerp
import yaml

from .pcd_io import pcd_points
from .layout import export_session, read_metadata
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
    if getattr(args, 'method', 'removert') != 'removert':
        from .update_backends import update_backend
        return update_backend(args)
    source = args.alignment.resolve()
    standard = source.is_dir()
    if standard:
        data = read_metadata(source)
        if data.get('stage') != 'merge' or data.get('pose_convention') != 'parent_from_sensor':
            raise ValueError('Removert needs a merged Session with common-frame sensor poses')
        merged_poses = load_poses(source / 'optimized_poses.txt', data['keyframes'])
        entries = data['source_sessions']
    else:
        data = read_yaml(source)
        if (data['version'], data['pose_convention']) != (1, 'map_from_sensor'):
            raise ValueError('Expected a version 1 alignment manifest with map_from_sensor poses')
        entries = data['sessions']
    names = list(entries)
    central = data['reference_session']
    queries = [name for name in names if name != central]
    query = args.query or (queries[0] if len(queries) == 1 else None)
    if query not in queries:
        raise ValueError('Removert needs one query session; select it with --query')
    pair = [{**entries[name], 'name': name, 'role': role}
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
    parameters.update(args.algorithm_parameters)
    output = args.output.resolve()
    with new_result(output, [source if standard else source.parent,
                             *(Path(row['session_dir']) for row in pair)]) as stage:
        (stage / 'poses').mkdir()
        trajectories = []
        for entry in pair:
            if standard:
                start = entry['first_keyframe']
                count = entry['keyframes']
                poses = merged_poses[start:start + count]
                if start < 0 or len(poses) != count:
                    raise ValueError(f"{entry['name']}: invalid merged frame range")
            else:
                poses = load_poses(source.parent / entry['poses'], entry['keyframes'])
            entry['poses'] = f'poses/{entry["name"]}.txt'
            destination = stage / entry['poses']
            write_poses(destination, poses)
            trajectories.append(destination)
        run_removert(parameters, pair, trajectories, stage, stage.parent / 'removert.yaml', True)
        for entry in pair:
            entry['stable_frames'] = f'stable_frames/{entry["role"]}'
            entry['stable_count'] = sum(1 for _ in (stage / entry['stable_frames']).glob('*.pcd'))
            print(f'{entry["name"]}: {entry["stable_count"]} stable frames', flush=True)
        assets = {}
        for entry, track in zip(pair, trajectories):
            assets[entry['name']] = dict(
                entry, trajectory=np.loadtxt(track, ndmin=2))
        changes = stage / 'changes'
        changes.mkdir()
        layers = []
        for name, files, color in [
            ('Strong PD', ['strong_pd_map.pcd'], [1., .62, .2, 1.]),
            ('Weak PD', ['weak_pd_map.pcd'], [.9, .8, .3, 1.]),
            ('Strong ND', ['strong_nd_map.pcd'], [1., .22, .19, 1.]),
            ('Weak ND', ['weak_nd_map.pcd'], [.8, .4, .2, 1.]),
            ('HD', ['central_sess_high_dyn.pcd', 'query_sess_high_dyn.pcd'], [.8, .34, 1., 1.]),
            ('LD', ['pd_map.pcd', 'nd_map.pcd'], [.25, .65, 1., 1.]),
        ]:
            available = []
            for filename in files:
                if (stage / filename).is_file():
                    (stage / filename).rename(changes / filename)
                    available.append(f'changes/{filename}')
            if available:
                layers.append(dict(name=name, files=available, color=color))
        for artifact in [*stage.glob('*.pcd'), *stage.glob('scans_*')]:
            if artifact.name != 'updated_map.pcd':
                artifact.rename(changes / artifact.name)
        export_session(stage, assets, data.get('method', 'unknown'), central, phase='removert',
                       copy_assets=getattr(args, 'copy_assets', False),
                       map_source=stage / 'updated_map.pcd', layers=layers, sampling=dict(
                           keyframe_gap=parameters.get('keyframe_gap', 10),
                           start_idx=parameters['start_idx'], end_idx=parameters['end_idx']))
        # Legacy BA and RViz readers still use the Removert native filenames.
        (stage / 'updated_map.pcd').symlink_to('optimized_map.pcd')
        write_yaml(stage / 'update.yaml', dict(version=1, method='removert', alignment=str(source), sessions=pair,
                                               removert_parameters=parameters))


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
        # Re-run change detection with the refined poses so added/removed
        # structures stay consistent with the final geometry.
        updated = stage / 'updated'
        if data.get('method', 'removert') == 'removert':
            run_removert(data['removert_parameters'], pair, trajectories, updated,
                         stage.parent / 'removert_final.yaml', False)
            (updated / 'updated_map.pcd').rename(stage / 'final_map.pcd')
        else:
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
