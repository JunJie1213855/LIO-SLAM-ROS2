"""Run backend-specific processes and normalize their pose and connectivity results."""
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess

from ament_index_python.packages import get_package_prefix, get_package_share_directory
import numpy as np
from scipy.spatial.transform import Rotation

from .layout import scan_files
from .workflow import run_node


def override_parameters(defaults, overrides, scope):
    if not isinstance(overrides, dict):
        raise ValueError(f"{scope}: expected a parameter mapping")
    result = defaults.copy()
    for key, value in overrides.items():
        if key not in defaults:
            raise ValueError(f"{scope}.{key}: unknown parameter")
        previous = defaults[key]
        field = f"{scope}.{key}"
        if isinstance(previous, dict):
            value = override_parameters(previous, value, field)
        elif type(previous) is float and type(value) is int:
            value = float(value)
        elif type(value) is not type(previous):
            raise ValueError(f"{field}: expected {type(previous).__name__}")
        result[key] = value
    return result


def lamm_settings(source, destination, overrides):
    text = source.read_text()
    for key, value in overrides.items():
        if not isinstance(key, str) or type(value) not in (int, float) or not np.isfinite(value):
            raise ValueError(f'LAMM features: expected a finite numeric setting for {key}')
        # Preserve OpenCV FileStorage matrices and the %YAML header.
        pattern = rf'^{re.escape(key)}:[ \t]*([-+0-9.eE]+)(?=[ \t]*(?:#|$))'
        text, count = re.subn(pattern, lambda match: f'{key}: {value}', text, flags=re.M)
        if count != 1:
            raise ValueError(f'LAMM features.{key}: expected one numeric field in {source}')
    destination.write_text(text)
    return destination


def lamm(sessions, config, native, overrides):
    share = Path(get_package_share_directory('btc_loop'))
    base = dict(icp_threshold=.3, dist_threshold=1.5, mean_threshold=15.,
                dist_threshold_multi=15., if_self=True, odomNoiseScore=1e-6,
                loopNoiseScore=.1, frame_num_threshold=50, threshold_frame_neighbour=30,
                if_debug=False)
    groups = override_parameters(dict(features={}, registration=base),
                                 {k: v for k, v in overrides.items() if k != 'features'}, 'lamm')
    features = overrides.get('features', {})
    if not isinstance(features, dict):
        raise ValueError('lamm.features: expected a parameter mapping')
    source = config or share / 'config/merge_outdoor.yaml'
    settings = lamm_settings(source, native.parent / 'lamm_features.yaml', features) if features else source
    run_node('btc_loop', 'rgb_multi_mapping', native.parent / 'lamm.yaml', dict(
        **groups['registration'], session_paths=list(map(str, sessions)),
        output_dir=str(native), setting_path=str(settings),
    ))
    output = native / 'pose_correct'
    graph = (output / 'multi_graph.txt').read_text()
    groups = re.split(r'^Number: ', graph, flags=re.M)[1:]
    components = [set(map(int, re.findall(r'^\[key\] (\d+)', group, re.M))) for group in groups]
    connected = next((component for component in components if 0 in component), {0})
    return [(i in connected, None, output / f'{i}.txt')
            for i in range(len(sessions))], output


def openlmm(sessions, config, native, overrides):
    # The native file loader reads the original Session directories directly.
    root = sessions[0].parent
    if any(session.parent != root for session in sessions):
        raise ValueError('Uni-Mapper Sessions must share a parent directory')
    for session in sessions:
        scans = scan_files(session)
        if sorted(scans) != scans:
            raise ValueError(f'{session}: Uni-Mapper requires lexically ordered scan IDs')
    share = Path(get_package_share_directory('open_lmm'))
    settings = native.parent / 'openlmm-config'
    source = config or share / 'config/merge'
    if not (source / 'config.json').is_file():
        raise ValueError(f'Provide the OpenLMM directory containing config.json: {source}')
    shutil.copytree(source, settings)
    config_path = settings / 'config.json'
    profile = json.loads(config_path.read_text())
    profile['directory'].update(root_dir_path=str(root), root_save_dir=str(native),
                                sub_dir_list=[p.name for p in sessions])
    descriptor = overrides.get('descriptor')
    if descriptor is not None:
        if descriptor not in ('scan_context', 'solid'):
            raise ValueError('uni_mapper.descriptor must be scan_context or solid')
        profile['global']['config_loop_detector'] = descriptor + '.json'
    config_path.write_text(json.dumps(profile, indent=2))

    groups = {}
    documents = {}
    for config_name, keys in (
        ('config_map_server', ('map_server',)),
        ('config_data_loader', ('data_loader',)),
        ('config_loop_detector', ('loop_detector', 'database', 'alignment')),
        ('config_backend_optimizer', ('backend_optimizer',)),
    ):
        path = settings / profile['global'][config_name]
        document = json.loads(path.read_text())
        documents[path] = (document, keys)
        groups.update((key, document[key]) for key in keys)
    locked = {
        'data_loader': {'data_loader_type', 'pose_format', 'pose_file_name', 'scan_type',
                        'scan_dir_name', 'extrinsic', 'delimiter'},
        'map_server': {'enable_map_updater', 'anchor_agent_index'},
        'alignment': {'feedback_mode'},
        'loop_detector': {'model', 'loop_detector_type'},
    }
    for key in locked:
        if isinstance(overrides.get(key), dict) and (locked[key] & overrides[key].keys()):
            raise ValueError(f'uni_mapper.{key}: input format and batch execution settings are fixed')
    effective = override_parameters(groups, {k: v for k, v in overrides.items() if k != 'descriptor'},
                                    'uni_mapper')
    effective['map_server'].update(enable_map_updater=False, anchor_agent_index=0)
    effective['alignment']['feedback_mode'] = 'automatic'
    for path, (document, keys) in documents.items():
        document.update((key, effective[key]) for key in keys)
        path.write_text(json.dumps(document, indent=2))

    output = execute_openlmm(settings)
    aligned = json.loads((output / 'map_alignments.json').read_text())['alignments']
    accepted_names = {entry['agent'] for entry in aligned}
    return [(i == 0 or p.name in accepted_names, None, output / f'optimized_poses_{p.name}.txt')
            for i, p in enumerate(sessions)], output


def execute_openlmm(settings):
    """Execute through the public action; runtime owns validation and commit."""
    import rclpy
    from rclpy.action import ActionClient
    from open_lmm_ros.action import ExecutePipeline

    binary = Path(get_package_prefix('open_lmm_ros')) / 'lib/open_lmm_ros/open_lmm_rosnode'
    name = f'open_lmm_batch_{os.getpid()}'
    process = subprocess.Popen([str(binary), '--ros-args', '-r', f'__node:={name}',
                                '-p', f'config_path:={settings}',
                                '-p', 'rviz_visualization_enabled:=false'])
    try:
        rclpy.init(args=[])
        node = rclpy.create_node(name + '_client')
        try:
            client = ActionClient(node, ExecutePipeline, f'/{name}/execute')
            for _ in range(30):
                if client.wait_for_server(timeout_sec=1.):
                    break
                if process.poll() is not None:
                    raise RuntimeError(f'Uni-Mapper exited with status {process.returncode}')
            else:
                raise RuntimeError('Uni-Mapper action server did not start')
            goal = ExecutePipeline.Goal()
            goal.kind = ExecutePipeline.Goal.RUN_ALL
            request = client.send_goal_async(goal)
            accepted = wait_reply(rclpy, node, process, request)
            if not accepted.accepted:
                raise RuntimeError('Uni-Mapper rejected the batch task')
            response = wait_reply(rclpy, node, process, accepted.get_result_async()).result
            if not response.success:
                raise RuntimeError(response.message)
        finally:
            node.destroy_node()
            rclpy.try_shutdown()
    finally:
        stop(process)
    return Path(response.output_directory)


def wait_reply(rclpy, node, process, future):
    while not future.done():
        if process.poll() is not None or not rclpy.ok():
            raise RuntimeError('Uni-Mapper stopped before completing the task')
        rclpy.spin_once(node, timeout_sec=.2)
    return future.result()


def stop(process):
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=10)
        except subprocess.TimeoutExpired:
            process.kill()
            process.wait()


def quaternion_poses(path, count, *, indexed=False):
    data = np.loadtxt(path, delimiter=',' if indexed else None, ndmin=2)
    if data.shape != (count, 8) or not np.isfinite(data).all():
        raise ValueError(f'{path}: expected {count} quaternion poses')
    if indexed:
        data = data[np.argsort(data[:, 0])]
        if not np.array_equal(data[:, 0], np.arange(count)):
            raise ValueError(f'{path}: frame IDs do not match the source Session')
    poses = np.concatenate((Rotation.from_quat(data[:, 4:]).as_matrix(),
                            data[:, 1:4, None]), axis=2)
    return poses.reshape(count, 12)
