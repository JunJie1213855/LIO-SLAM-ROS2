"""GUI-independent Session inspection, projected selection and run snapshots."""
from contextlib import contextmanager
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
import copy
import ctypes
import fcntl
from importlib.util import module_from_spec, spec_from_file_location
import sys
import json
import os
import shutil
import subprocess
import uuid
import numpy as np
import yaml

from .global_map import load_display_cloud, read_pose_matrices

ROOT = Path(__file__).resolve().parents[2]
CONFIG_FILES = {'backend': 'backend/nclt.yaml', 'registration': 'registration/nclt.yaml',
                'adapter': 'adapter/se3_lio_nclt.yaml', 'descriptor': 'descriptor/nclt.yaml'}


@dataclass
class SessionInfo:
    path: Path
    manifest: dict
    poses: np.ndarray
    map_path: Path | None
    descriptors: tuple


def inspect_session(path):
    path = Path(path).expanduser().resolve(strict=True)
    if (path / 'session.incomplete').exists():
        raise ValueError('Session is not finalized (session.incomplete exists).')
    for name in ['session.yaml', 'optimized_poses.txt', 'odom_poses.txt', 'times.txt', 'posegraph.g2o']:
        if not (path / name).is_file():
            raise ValueError('Missing Session file: ' + name)
    manifest = yaml.safe_load((path / 'session.yaml').read_text())
    if (manifest.get('scan_frame') != 'sensor' or manifest.get('descriptor_frame') != 'sensor'
            or manifest.get('pose_convention') != 'parent_from_sensor'):
        raise ValueError('Expected sensor-frame scans/descriptors and parent_from_sensor poses.')
    poses = read_pose_matrices(path / 'optimized_poses.txt')
    if len(poses) != manifest.get('keyframes') or len(read_pose_matrices(path / 'odom_poses.txt')) != len(poses):
        raise ValueError('Session pose counts do not match the manifest.')
    if not (path / 'Scans').is_dir():
        raise ValueError('Missing Scans directory.')
    descriptors = tuple(kind for kind, folder in [('solid', 'SOLiDs'), ('sc', 'SCs')]
                        if (path / folder).is_dir())
    if not descriptors:
        raise ValueError('No cached SOLiDs or SCs found.')
    map_path = path / 'optimized_map.pcd'
    return SessionInfo(path, manifest, poses, map_path if map_path.is_file() else None, descriptors)


def load_session_cloud(session, poses, map_path, cancelled, progress=None):
    """Load the saved map or transform all sensor-local scans into map coordinates."""
    if map_path and map_path.is_file():
        return load_display_cloud(map_path)
    import open3d as o3d

    positions, intensities = [], []
    for index, pose in enumerate(poses):
        if cancelled():
            return None
        path = session / 'Scans' / f'{index:06d}.pcd'
        scan = o3d.t.io.read_point_cloud(str(path))
        if scan.is_empty():
            raise ValueError(f'Empty or unreadable scan {index}')
        xyz = scan.point.positions.numpy()
        finite = np.isfinite(xyz).all(1)
        positions.append(xyz[finite] @ pose[:3, :3].T + pose[:3, 3])
        intensities.append(scan.point.intensity.numpy().reshape(-1)[finite]
                           if 'intensity' in scan.point else np.zeros(finite.sum()))
        if progress is not None and index % 100 == 0:
            progress(index + 1, len(poses))
    xyz = np.concatenate(positions)
    channels = {'height': xyz[:, 2].copy(), 'intensity': np.concatenate(intensities)}
    return o3d.geometry.PointCloud(o3d.utility.Vector3dVector(xyz)), channels


def read_loop_edges(graph_path, pose_count):
    """Identify loop edges using the same non-consecutive vertex rule as session_recheck."""
    edges = []
    with graph_path.open() as graph:
        for line in graph:
            columns = line.split(maxsplit=3)
            if not columns or columns[0] != 'EDGE_SE3:QUAT':
                continue
            first, second = map(int, columns[1:3])
            if not 0 <= first < second < pose_count:
                raise ValueError(f'Invalid edge {first}, {second} in {graph_path}')
            if second > first + 1:
                edges.append((first, second))
    return np.asarray(edges, dtype=int).reshape(-1, 2)


def projected_indices(positions, matrix, width, height, rectangle):
    """Screen-space selection; all in-frustum depths, with screen y downward."""
    if width <= 0 or height <= 0:
        return np.empty(0, dtype=int)
    points = np.asarray(positions, dtype=float)
    matrix = np.asarray(matrix, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3 or matrix.shape != (4, 4):
        raise ValueError('Invalid projection inputs.')
    clip = np.column_stack([points, np.ones(len(points))]) @ matrix.T
    valid = np.isfinite(clip).all(axis=1) & (clip[:, 3] > 0)
    ndc = clip[:, :3] / np.maximum(clip[:, 3:4], 1e-12)
    valid &= (np.abs(ndc) <= 1).all(axis=1)
    screen = np.column_stack([(ndc[:, 0]+1)*width/2, (1-ndc[:, 1])*height/2])
    x0, y0, x1, y1 = rectangle
    left, right = sorted([x0, x1]); top, bottom = sorted([y0, y1])
    return np.flatnonzero(valid & (screen[:, 0] >= left) & (screen[:, 0] <= right)
                         & (screen[:, 1] >= top) & (screen[:, 1] <= bottom))


def apply_selection(previous, picked, mode, count):
    picked = {int(i) for i in picked if 0 <= int(i) < count}
    if mode == 'Add':
        return set(previous) | picked
    if mode == 'Remove':
        return set(previous) - picked
    if mode == 'Replace':
        return picked
    raise ValueError('Unknown selection mode: ' + mode)


def load_offline_binding():
    """Load the extension built for this interpreter from the workspace."""
    from importlib.machinery import EXTENSION_SUFFIXES

    name = '_rpgo_offline'
    if name in sys.modules:
        return sys.modules[name]
    for directory in (ROOT / 'install/rpgo/lib/rpgo', ROOT / 'build/rpgo'):
        for suffix in EXTENSION_SUFFIXES:
            path = directory / (name + suffix)
            if path.is_file():
                spec = spec_from_file_location(name, path)
                module = module_from_spec(spec)
                spec.loader.exec_module(module)
                sys.modules[name] = module
                return module
    raise ImportError('Build RPGO with RPGO_BUILD_OFFLINE_PYTHON=ON for this Python interpreter.')


class SessionPreview:
    """Cache a bounded set of sensor-local samples for corrected map display."""

    def __init__(self, session, point_budget=1_000_000):
        self.session = session
        self.point_budget = point_budget
        self.samples = None

    def build(self, poses, cancelled, progress):
        import open3d as o3d

        if self.samples is None:
            samples = []
            frame_count = min(len(poses), self.point_budget)
            points_per_frame = max(1, self.point_budget // frame_count)
            for index in range(frame_count):
                if cancelled():
                    return None
                frame = index * len(poses) // frame_count
                path = self.session / 'Scans' / f'{frame:06d}.pcd'
                scan = o3d.t.io.read_point_cloud(str(path))
                if scan.is_empty():
                    raise ValueError(f'Empty or unreadable scan {frame}')
                xyz = scan.point.positions.numpy()
                ids = np.flatnonzero(np.isfinite(xyz).all(axis=1))
                if len(ids) > points_per_frame:
                    ids = ids[np.arange(points_per_frame) * len(ids) // points_per_frame]
                intensity = (scan.point.intensity.numpy().reshape(-1)[ids]
                             if 'intensity' in scan.point else np.zeros(len(ids), dtype=np.float32))
                samples.append((frame, xyz[ids], intensity))
                if index % 100 == 0:
                    progress(index + 1, frame_count)
            self.samples = samples

        data = np.empty((sum(len(xyz) for _, xyz, _ in self.samples), 4), dtype=np.float32)
        offset = 0
        for index, xyz, intensity in self.samples:
            if cancelled():
                return None
            pose = poses[index]
            rows = data[offset:offset + len(xyz)]
            rows[:, :3] = xyz @ pose[:3, :3].T + pose[:3, 3]
            rows[:, 3] = intensity
            offset += len(xyz)
        return data


def find_binary(explicit=None):
    candidates = [Path(explicit)] if explicit else [ROOT / 'install/rpgo/lib/rpgo/rpgo_session_recheck',
                                                   ROOT / 'build/rpgo/rpgo_session_recheck']
    return next((p.resolve() for p in candidates if p.is_file() and os.access(p, os.X_OK)), None)


def capabilities(binary):
    if binary is None:
        return {}
    try:
        result = subprocess.run([str(binary), '--capabilities'], capture_output=True, text=True, timeout=10, check=True)
        return json.loads(result.stdout)
    except (OSError, subprocess.SubprocessError, ValueError):
        return {}


def load_profiles(config_root):
    profiles = {}
    for group, name in CONFIG_FILES.items():
        node = yaml.safe_load((Path(config_root) / name).read_text())
        profiles[group] = node['loop_backend_node']['ros__parameters']
    return profiles


def find_previous_result(session, output_root):
    """Find a finished result previously created from this recording in the output root."""
    root = Path(output_root).expanduser().resolve()
    for run in sorted(root.glob('run_*'), reverse=True):
        result = run / 'result'
        if (not (result / 'summary.yaml').is_file() or (result / 'session.incomplete').exists()
                or (result / 'recheck.incomplete').exists()):
            continue
        try:
            job = json.loads((run / 'job.json').read_text())
        except (OSError, ValueError):
            continue
        if isinstance(job, dict) and job.get('session') == str(session):
            metadata = yaml.safe_load((result/'session.yaml').read_text())
            report = yaml.safe_load((result/'summary.yaml').read_text())
            if metadata.get('source_sessions') and report.get('graph_restore_policy') != 'saved_edges_multitrack':
                continue
            return result
    return None


def prepare_job(info, selected, profiles, output_root, binary, save_map=True, map_voxel=.2, *,
                previous_result=None):
    """Freeze exact selected IDs and effective YAMLs outside the input Session."""
    original_path = info.path
    if previous_result is not None:
        previous = inspect_session(previous_result)
        if ((previous.path / 'recheck.incomplete').exists()
                or not (previous.path / 'summary.yaml').is_file()):
            raise ValueError('Previous correction result is not finalized.')
        if len(previous.poses) != len(info.poses):
            raise ValueError('Previous correction result has a different keyframe count.')
        report = yaml.safe_load((previous.path/'summary.yaml').read_text())
        if previous.manifest.get('source_sessions') and report.get('graph_restore_policy') != 'saved_edges_multitrack':
            raise ValueError('This merged correction used legacy graph recovery. Reload the original merged Session and start a fresh correction.')
        info = previous
    ids = sorted(set(int(i) for i in selected))
    if not ids or any(i < 0 or i >= len(info.poses) for i in ids):
        raise ValueError('Select at least one valid query pose.')
    output_root = Path(output_root).expanduser().resolve()
    if any(path == output_root or path in output_root.parents for path in (original_path, info.path)):
        raise ValueError('Output root must be outside the source Session.')
    if not np.isfinite(map_voxel) or map_voxel < 0:
        raise ValueError('Map voxel must be finite and nonnegative.')
    config = copy.deepcopy(profiles)
    backend = config['backend']
    if 'enable_pcm' in backend:
        if type(backend['enable_pcm']) is not bool:
            raise ValueError('enable_pcm must be true or false.')
        backend['graph_solver'] = 'kimera_pcm' if backend['enable_pcm'] else 'isam2'
    # Offline candidate/submap construction uses frame order, not sensor clocks.
    config['backend']['loop_min_time_separation_s'] = 0.
    config['registration']['registration_submap_max_duration_s'] = 0.
    descriptor = config['descriptor'].get('descriptor', 'solid')
    if descriptor not in info.descriptors:
        raise ValueError('Selected descriptor cache is absent: ' + descriptor)
    for group, prefix in [('scan_context', 'sc'), ('solid', 'solid')]:
        for key, value in info.manifest.get(group, {}).items():
            config['descriptor'][prefix + '_' + key] = value
    r = config['registration']
    coarse_method = r.setdefault('coarse_registration_method', 'none')
    if coarse_method not in ('none', 'kiss_matcher'):
        raise ValueError('coarse_registration_method must be none or kiss_matcher.')
    if coarse_method == 'kiss_matcher':
        cap = r.get('kiss_matcher_max_correspondences', 1000)
        if not 3 <= r.get('coarse_min_inliers', 6) <= cap <= 10000:
            raise ValueError('KISS-Matcher correspondence cap must be at least the coarse inlier minimum and at most 10000.')
        if not np.isfinite(r.get('kiss_matcher_voxel_size_m', .5)) or r.get('kiss_matcher_voxel_size_m', .5) < .005:
            raise ValueError('KISS-Matcher voxel size must be at least 0.005 m.')
    for key in ['quality_min_source_overlap', 'quality_min_current_frame_overlap']:
        if not 0 < r.get(key, .8) < 1:
            raise ValueError(key + ' must be between 0 and 1.')
    device, algorithm = r.get('registration_device', 'cpu'), r.get('registration_algorithm', 'gicp')
    if device != 'cpu' or algorithm not in ('gicp', 'gicp_st', 'vgicp'):
        raise ValueError('Unsupported algorithm/device pair: ' + algorithm + '/' + device)
    adapter = np.asarray(config['adapter'].get('body_from_sensor', [0.]*6), dtype=float)
    if adapter.shape != (6,) or not np.isfinite(adapter).all():
        raise ValueError('Adapter requires six finite body_from_sensor values.')
    output_root.mkdir(parents=True, exist_ok=True)
    run = output_root / ('run_' + datetime.now().strftime('%Y%m%d_%H%M%S') + '_' + uuid.uuid4().hex[:6])
    run.mkdir()
    for group, name in CONFIG_FILES.items():
        p = run / 'config' / name
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_text(yaml.safe_dump({'loop_backend_node': {'ros__parameters': config[group]}}, sort_keys=False))
    queries = run / 'query_ids.txt'
    queries.write_text(''.join(f'{i}\n' for i in ids))
    result = info.path if previous_result is not None else run / 'result'
    staged = result.with_name(f'.rpgo-{run.name}') if previous_result is not None else result
    command = [str(binary), '--session', str(info.path), '--output', str(staged),
               '--config-root', str(run / 'config'), '--query-ids', str(queries),
               '--map-voxel', str(map_voxel)]
    if previous_result is not None:
        command.append('--incremental-output')
    if save_map:
        command.append('--save-map')
    (run / 'job.json').write_text(json.dumps({'session': str(info.path), 'result': str(result),
                                            'query_ids': ids, 'command': command,
                                            'map_sampling': 'full display'}, indent=2))
    return run, command


@contextmanager
def lock_result(result):
    # Lock the stable path's parent entry so the lock survives a directory exchange.
    with result.with_name(f'.{result.name}.rpgo.lock').open('a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise ValueError('Another correction is updating this result.') from exc
        yield


def publish_result(staged, result):
    """Publish a complete correction, reusing unchanged files by hard link."""
    if ((staged / 'recheck.incomplete').exists()
            or any(not (staged / name).is_file() for name in
                   ('summary.yaml', 'session.yaml', 'optimized_poses.txt', 'posegraph.g2o'))):
        raise ValueError('Backend did not finalize its result.')
    if staged == result:
        if (staged / 'session.incomplete').exists():
            raise ValueError('Backend did not finalize its result.')
        return

    if not (staged / 'session.incomplete').is_file():
        raise ValueError('Expected staged incremental output.')
    # A cached map from the previous poses would disagree with the newly published trajectory.
    replaced = {path.name for path in staged.iterdir()} | {'optimized_map.pcd'}
    shutil.copytree(result, staged, symlinks=True, copy_function=os.link, dirs_exist_ok=True,
                    ignore=lambda path, names: replaced.intersection(names) if Path(path) == result else [])
    (staged / 'session.incomplete').unlink()

    # On Linux, exchanging both directories in one operation keeps the public Session path valid.
    renameat2 = ctypes.CDLL(None, use_errno=True).renameat2
    renameat2.argtypes = [ctypes.c_int, ctypes.c_char_p, ctypes.c_int, ctypes.c_char_p, ctypes.c_uint]
    renameat2.restype = ctypes.c_int
    at_fdcwd, rename_exchange = -100, 2
    if renameat2(at_fdcwd, os.fsencode(staged), at_fdcwd, os.fsencode(result), rename_exchange):
        error = ctypes.get_errno()
        raise OSError(error, os.strerror(error), str(result))
