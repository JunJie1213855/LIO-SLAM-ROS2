"""Public ROS-action adapter for OpenLMM HMM-MOS and ERASOR updates.

Each source is the sole anchor of a fresh runtime. The native transaction,
resource admission and plugin lifecycle remain owned by OpenLMM.
"""
import json
from pathlib import Path
import re
import shutil

import numpy as np
from scipy.spatial import cKDTree
from ament_index_python.packages import get_package_share_directory

from .backends import execute_openlmm, override_parameters, quaternion_poses
from .update_backends import input_views, read_cloud, save_cloud
from .layout import scan_files


def read_json(path):
    # OpenLMM ships JSON with comments; preserve quoted URLs and escaped strings.
    text = Path(path).read_text()
    text = re.sub(r'("(?:\\.|[^"\\])*")|(/\*.*?\*/|//[^\n]*)',
                  lambda m: m.group(1) or '', text, flags=re.S)
    return json.loads(text)


def prepare_config(settings, share, source, method, views, native, name, count, parameters):
    shutil.copytree(source, settings)
    profile = read_json(settings / 'config.json')
    for key, value in profile['global'].items():
        if key.startswith('config_') and key != 'config_path':
            target = (settings / value).resolve()
            if not target.is_relative_to(settings.resolve()) or not target.is_file():
                raise ValueError(f'OpenLMM {key} must reference a file inside algorithm_config')
    documents = {}
    for field, key in [('config_data_loader', 'data_loader'), ('config_map_server', 'map_server')]:
        path = settings / profile['global'][field]
        documents[key] = (path, read_json(path))
    remover = read_json(share / f'config/core/dynamic_remover/{method}.json')
    defaults = {key: doc[key] for key, (_, doc) in documents.items()}
    defaults['dynamic_remover'] = remover['dynamic_remover']
    locked = {
        'data_loader': {'data_loader_type', 'pose_format', 'pose_file_name', 'scan_type', 'scan_dir_name', 'extrinsic', 'delimiter'},
        'map_server': {'enable_map_updater', 'anchor_agent_index', 'parallel_data_load', 'parallel_map_update', 'max_parallel_agents'},
        'dynamic_remover': {'model', 'dynamic_remover_type', 'replace_intensity'},
    }
    for group, keys in locked.items():
        if isinstance(parameters.get(group), dict) and parameters[group].keys() & keys:
            raise ValueError(f'{method}.{group}: input format, method and execution settings are fixed')
    effective = override_parameters(defaults, parameters, method)
    effective['data_loader'].update(data_loader_type='file_based', pose_format='kitti',
        pose_file_name='optimized_poses.txt', scan_type='pcd', scan_dir_name='Scans',
        extrinsic=[0, 0, 0, 0, 0, 0, 1], delimiter=' ')
    effective['map_server'].update(enable_map_updater=True, anchor_agent_index=0,
        parallel_data_load=False, parallel_map_update=False, max_parallel_agents=1)
    # Label mode includes dynamic points in getStaticMap(); it must be disabled.
    effective['dynamic_remover'].update(model=method,
        dynamic_remover_type='online' if method == 'hmm_mos' else 'offline', replace_intensity=False)
    for key, (path, document) in documents.items():
        document[key] = effective[key]
        path.write_text(json.dumps(document, indent=2))
    (settings / 'update_remover.json').write_text(json.dumps({'dynamic_remover': effective['dynamic_remover']}, indent=2))
    profile['global']['config_dynamic_remover'] = 'update_remover.json'
    # One anchor, no cross-session matching; suppress all intra-loop factors.
    optimizer = settings / profile['global']['config_backend_optimizer']
    document = read_json(optimizer)
    document['backend_optimizer']['min_loop_frame_gap'] = count + 1
    optimizer.write_text(json.dumps(document, indent=2))
    profile['directory'].update(root_dir_path=str(views), root_save_dir=str(native), sub_dir_list=[name])
    profile['global']['config_path'] = ''
    (settings / 'config.json').write_text(json.dumps(profile, indent=2))


def openlmm_update(stage, args, entries, parameters):
    share = Path(get_package_share_directory('open_lmm'))
    source = args.algorithm_config or share / 'config/merge'
    if not (source / 'config.json').is_file():
        raise ValueError('OpenLMM algorithm_config must be a directory containing config.json')
    views = stage / 'backend_inputs'
    input_views(views, entries)
    native = stage / args.method
    native.mkdir()
    import open3d as o3d
    kept_maps, intensities, removed_parts, trees = [], [], [], {}
    tolerance = float(args.algorithm_parameters.get('stable_max_distance_m', .35))
    for name, entry in entries.items():
        settings = native / name / 'config'
        settings.parent.mkdir()
        prepare_config(settings, share, source, args.method, views, settings.parent / 'results',
                       name, entry['keyframes'], parameters)
        output = execute_openlmm(settings)
        track = quaternion_poses(output / f'optimized_poses_{name}.txt', entry['keyframes'], indexed=True)
        if not np.allclose(track, entry['trajectory'], atol=1e-4, rtol=0.):
            raise ValueError(f'{args.method}: native runtime unexpectedly changed the supplied poses for {name}')
        entry['trajectory'] = track
        map_path = output / f'global_map_{name}.pcd'
        kept = read_cloud(map_path)
        cloud = o3d.t.io.read_point_cloud(str(map_path))
        intensities.append(cloud.point.intensity.numpy().reshape(-1, 1).copy()
                           if 'intensity' in cloud.point else np.zeros((len(kept), 1), dtype=np.float32))
        del cloud
        trees[name] = cKDTree(kept)
        kept_maps.append(kept)
        poses = track.reshape(-1, 3, 4)
        for i, scan in enumerate(scan_files(Path(entry['session_dir']))):
            xyz = read_cloud(scan)
            world = xyz @ poses[i, :, :3].T + poses[i, :, 3]
            distances = trees[name].query(world, distance_upper_bound=tolerance)[0]
            removed_parts.append(world[distances > tolerance])
    combined = o3d.t.geometry.PointCloud(o3d.core.Tensor(np.concatenate(kept_maps).astype(np.float32)))
    combined.point.intensity = o3d.core.Tensor(np.concatenate(intensities).astype(np.float32))
    if not o3d.t.io.write_point_cloud(str(stage / 'backend_map.pcd'), combined):
        raise RuntimeError('Cannot write OpenLMM static map')
    (stage / 'changes').mkdir(exist_ok=True)
    layers = []
    if save_cloud(stage / 'changes/removed.pcd', np.concatenate(removed_parts)):
        layers.append(dict(name='Not represented in static map', files=['changes/removed.pcd'], color=[1., .15, .15, 1.]))
    # Relocate only adapter-owned task configs; preserve native committed snapshots verbatim.
    for path in native.glob('*/config/config.json'):
        text = path.read_text()
        path.write_text(text.replace(str(stage), str(args.output)))
    return layers, lambda name, index: trees[name]
