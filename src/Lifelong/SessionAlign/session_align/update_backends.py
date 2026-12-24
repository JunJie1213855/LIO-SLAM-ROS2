"""ELitePP and M-detector adapters for the common update/BA Session workflow."""
from pathlib import Path
import shutil
import subprocess
import sys

import numpy as np
from scipy.spatial import cKDTree

from .layout import export_session, read_metadata, scan_files
from .pcd_io import pcd_points
from .workflow import load_poses, new_result, read_yaml, run_node, write_poses, write_yaml


def collect_sources(paths, keep_alignment):
    """Expand merged manifests without treating clock resets as one sensor sequence."""
    entries = {}
    seen = set()

    def visit(path, inherited=None, ancestors=()):
        path = path.resolve()
        if path in ancestors:
            raise ValueError(f'Cyclic Session sources: {path}')
        if any((path / marker).exists() for marker in ('session.incomplete', 'recheck.incomplete')):
            raise ValueError(f'Incomplete Session: {path}')
        meta = read_metadata(path)
        if (meta.get('version'), meta.get('scan_frame'), meta.get('pose_convention')) != (1, 'sensor', 'parent_from_sensor'):
            raise ValueError(f'{path}: expected a standard sensor-frame Session')
        count = meta['keyframes']
        poses = load_poses(path / 'optimized_poses.txt', count)
        if inherited is not None and keep_alignment:
            poses = inherited
        sources = meta.get('source_sessions')
        if sources:
            cursor = 0
            for source in sources.values():
                if not source['aligned']:
                    continue
                start, size = source['first_keyframe'], source['keyframes']
                if start != cursor or size < 1 or start + size > count:
                    raise ValueError(f'Invalid source ranges: {path}')
                child = Path(source['session_dir'])
                if not child.is_absolute():
                    child = path / child
                if read_metadata(child).get('keyframes') != size:
                    raise ValueError(f'Source count mismatch: {child}')
                visit(child, poses[start:start + size] if keep_alignment else None, (*ancestors, path))
                cursor += size
            if cursor != count:
                raise ValueError(f'Source ranges do not cover {path}')
            return
        scans = scan_files(path)
        stamps = np.loadtxt(path / 'times.txt', ndmin=1)
        if len(scans) != count or poses.shape != (count, 4, 4) or stamps.shape != (count,) or not np.isfinite(stamps).all() or np.any(np.diff(stamps) < 0):
            raise ValueError(f'{path}: mismatched frames or invalid timestamps')
        if path in seen or path.name in entries:
            raise ValueError(f'Duplicate source path or directory name: {path}')
        seen.add(path)
        entries[path.name] = dict(session_dir=str(path), keyframes=count, aligned=True,
                                  constraints=None, trajectory=poses[:, :3].reshape(count, 12))

    for path in paths:
        visit(path)
    if not entries:
        raise ValueError('No aligned source Sessions')
    return entries


def read_cloud(path):
    import open3d as o3d
    cloud = o3d.io.read_point_cloud(str(path))
    xyz = np.asarray(cloud.points)
    if not len(xyz) or not np.isfinite(xyz).all():
        raise ValueError(f'Empty or invalid cloud: {path}')
    return xyz


def save_cloud(path, xyz):
    import open3d as o3d
    if not len(xyz):
        return False
    if not o3d.io.write_point_cloud(str(path), o3d.geometry.PointCloud(o3d.utility.Vector3dVector(xyz))):
        raise RuntimeError(f'Cannot write {path}')
    return True


def input_views(directory, entries):
    directory.mkdir()
    for name, entry in entries.items():
        source = Path(entry['session_dir'])
        view = directory / name
        view.mkdir()
        (view / 'Scans').symlink_to(source / 'Scans', target_is_directory=True)
        shutil.copyfile(source / 'times.txt', view / 'times.txt')
        np.savetxt(view / 'optimized_poses.txt', entry['trajectory'], fmt='%.17g')
        write_yaml(view / 'session.yaml', dict(version=1, keyframes=entry['keyframes'],
                   scan_frame='sensor', pose_convention='parent_from_sensor'))


def export_observations(stage, entries, retained_for_frame, distance, minimum):
    """Filter original sensor observations against each backend's retained geometry."""
    import open3d as o3d
    manifests = []
    for name, entry in entries.items():
        folder = stage / 'stable_frames' / name
        folder.mkdir(parents=True)
        poses = np.asarray(entry['trajectory']).reshape(-1, 3, 4)
        saved = 0
        for i, path in enumerate(scan_files(Path(entry['session_dir']))):
            cloud = o3d.t.io.read_point_cloud(str(path))
            xyz = cloud.point.positions.numpy()
            finite = np.isfinite(xyz).all(axis=1)
            ids = np.flatnonzero(finite)
            world = xyz[finite] @ poses[i, :, :3].T + poses[i, :, 3]
            tree = retained_for_frame(name, i)
            keep = tree.query(world, distance_upper_bound=distance)[0] <= distance if tree is not None else np.zeros(len(world), bool)
            ids = ids[keep]
            if len(ids) < minimum:
                continue
            selected = cloud.select_by_index(o3d.core.Tensor(ids.astype(np.int64)))
            if not o3d.t.io.write_point_cloud(str(folder / f'{i:06d}.pcd'), selected):
                raise RuntimeError(f'Cannot write static observation {name}/{i}')
            saved += 1
        (stage / 'poses').mkdir(exist_ok=True)
        track_path = stage / 'poses' / f'{name}.txt'
        np.savetxt(track_path, poses.reshape(-1, 12), fmt='%.17g')
        manifests.append(dict(session_dir=entry['session_dir'], name=name, keyframes=entry['keyframes'],
                              aligned=True, poses=f'poses/{name}.txt', stable_frames=f'stable_frames/{name}',
                              stable_count=saved, role='source'))
    return manifests


def elitepp(stage, args, entries, parameters):
    allowed = {'registration', 'dor', 'seed'}
    if parameters.keys() - allowed:
        raise ValueError(f'Unknown ELitePP groups: {sorted(parameters.keys() - allowed)}')
    # Validate parameter groups before starting an expensive subprocess.
    try:
        from elitepp.pipeline import load_config
    except ImportError as error:
        raise RuntimeError('Install ELitePP in the Python environment running ROS launch (pip install -e src/Lifelong/ELitePP)') from error
    views = stage / 'backend_inputs'
    input_views(views, entries)
    native = stage / 'elitepp'
    task = stage / 'backend_task.yaml'
    config = dict(dataset_dir=str(views), output_dir=str(native), sessions=list(entries), **parameters)
    write_yaml(task, config)
    load_config(task)
    subprocess.run([sys.executable, '-m', 'elitepp.pipeline', str(task)], check=True)
    for name, entry in entries.items():
        poses = load_poses(native / name / 'aligned_poses.txt', entry['keyframes'])
        entry['trajectory'] = poses[:, :3].reshape(-1, 12)
    last = native / list(entries)[-1]
    shutil.copyfile(last / 'lifelong_map.pcd', stage / 'backend_map.pcd')
    layers = []
    removed = last / 'lifelong_removed.pcd'
    if removed.is_file() and pcd_points(removed):
        (stage / 'changes').mkdir(exist_ok=True)
        shutil.copyfile(removed, stage / 'changes/removed.pcd')
        layers.append(dict(name='Removed (last integration)', files=['changes/removed.pcd'], color=[1., .15, .15, 1.]))
    # Keep all native products usable after the transaction directory is renamed.
    for path in (task, native / 'config.yaml'):
        document = read_yaml(path)
        document.update(dataset_dir=str(args.output / 'backend_inputs'), output_dir=str(args.output / 'elitepp'))
        write_yaml(path, document)
    tree = cKDTree(read_cloud(stage / 'backend_map.pcd'))
    return layers, lambda name, index: tree


def flatten(document, prefix=''):
    result = {}
    for key, value in document.items():
        if not isinstance(key, str):
            raise ValueError('Detector parameter names must be strings')
        if isinstance(value, dict):
            result.update(flatten(value, prefix + key + '.'))
        elif value is not None:
            result[prefix + key] = value
    return result


def m_detector(stage, args, entries, parameters):
    from ament_index_python.packages import get_package_share_directory
    share = Path(get_package_share_directory('m_detector'))
    defaults = read_yaml(args.params_file or share / 'config/load_config_avia.yaml')
    defaults = flatten(defaults.get('/**', {}).get('ros__parameters', defaults))
    overrides = flatten(parameters)
    if overrides.keys() - defaults.keys():
        raise ValueError(f'Unknown detector parameters: {sorted(overrides.keys() - defaults.keys())}')
    locked = {'session_dir', 'load_dir', 'output_dir', 'dir_back', 'steady_save', 'dyn_obj.save_file'}
    if overrides.keys() & locked:
        raise ValueError('Detector paths come from the task Session and output_dir')
    defaults.update(overrides)
    views = stage / 'backend_inputs'
    input_views(views, entries)
    native = stage / 'm_detector'
    native.mkdir()
    all_static, removed_parts = [], []
    for name, entry in entries.items():
        output = native / name
        run_node('m_detector', 'load_cloud_rgb', stage.parent / f'{name}-detector.yaml', {
            **defaults, 'session_dir': str(views / name), 'load_dir': '', 'output_dir': str(output), 'is_rgb': False,
            'setting_path': str(args.algorithm_config or share / 'config/config_multi_mapping.yaml')})
        all_static.append(read_cloud(output / 'twice_saved/twice_scan.pcd'))
        poses = np.asarray(entry['trajectory']).reshape(-1, 3, 4)
        for i, scan in enumerate(scan_files(Path(entry['session_dir']))):
            xyz = read_cloud(scan)
            world = xyz @ poses[i, :, :3].T + poses[i, :, 3]
            kept_file = output / 'twice_saved' / f'{i + 1}.pcd'
            if kept_file.is_file() and pcd_points(kept_file):
                tree = cKDTree(read_cloud(kept_file))
                removed_parts.append(world[tree.query(world, distance_upper_bound=.001)[0] > .001])
            else:
                removed_parts.append(world)
    save_cloud(stage / 'backend_map.pcd', np.concatenate(all_static))
    (stage / 'changes').mkdir(exist_ok=True)
    layers = []
    if save_cloud(stage / 'changes/removed.pcd', np.concatenate(removed_parts)):
        layers.append(dict(name='Removed by detector', files=['changes/removed.pcd'], color=[1., .15, .15, 1.]))
    def retained(name, index):
        path = native / name / 'twice_saved' / f'{index + 1}.pcd'
        return cKDTree(read_cloud(path)) if path.is_file() and pcd_points(path) else None
    return layers, retained


def update_backend(args):
    paths = args.sessions or [args.alignment]
    if any(not path.is_dir() for path in paths):
        raise ValueError('Update inputs must be standard Session directories')
    entries = collect_sources(paths, keep_alignment=args.method != 'elitepp')
    parameters = args.algorithm_parameters.copy()
    distance = parameters.pop('stable_max_distance_m', {'elitepp': .2, 'm_detector': .001, 'hmm_mos': .35, 'erasor': .35}[args.method])
    minimum = parameters.pop('stable_min_points', 30)
    if type(distance) not in (int, float) or not np.isfinite(distance) or distance <= 0 or type(minimum) is not int or minimum < 1:
        raise ValueError('Invalid static observation distance or minimum point count')
    # Separate raw Sessions do not imply a shared map frame for M-detector.
    if args.method != 'elitepp' and args.sessions and len(args.sessions) > 1:
        raise ValueError(f'{args.method} does not align Sessions: pass one Session or an already merged session')
    protected = [*paths, *(Path(entry['session_dir']) for entry in entries.values())]
    with new_result(args.output, protected) as stage:
        if args.method in ('hmm_mos', 'erasor'):
            from .openlmm_update import openlmm_update
            backend = openlmm_update
        else:
            backend = elitepp if args.method == 'elitepp' else m_detector
        layers, retained = backend(stage, args, entries, parameters)
        if pcd_points(stage / 'backend_map.pcd') < 1:
            raise ValueError(f'{args.method}: empty updated map')
        manifests = export_observations(stage, entries, retained, distance, minimum)
        export_session(stage, entries, args.method, next(iter(entries)), phase=args.method,
                       copy_assets=args.copy_assets, map_source=stage / 'backend_map.pcd', layers=layers)
        (stage / 'updated_map.pcd').symlink_to('optimized_map.pcd')
        write_yaml(stage / 'update.yaml', dict(version=1, method=args.method, sessions=manifests,
                   observation_kind='backend_static_observations', algorithm_parameters=args.algorithm_parameters))
