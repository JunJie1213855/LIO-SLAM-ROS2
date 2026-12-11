"""Standard Session reading and export for offline map stages."""
from pathlib import Path
import shutil

import numpy as np
import yaml


def read_metadata(path):
    return yaml.safe_load((path / 'session.yaml').read_text())


def scan_files(session):
    scans = sorted((session / 'Scans').glob('*.pcd'), key=lambda p: int(p.stem))
    if not scans or any(not p.is_file() or int(p.stem) != i for i, p in enumerate(scans)):
        raise ValueError(f'{session}: expected continuous PCD frame IDs from zero')
    return scans


def sc_directory(session):
    standard = session / 'SCs'
    return standard if standard.is_dir() else session / 'SCDs'


def graph_file(session):
    for name in ('posegraph.g2o', 'singlesession_posegraph.g2o'):
        candidate = session / name
        if candidate.is_file():
            return candidate
    raise FileNotFoundError(f'Missing posegraph.g2o in {session} (legacy singlesession_posegraph.g2o also absent)')


def timestamp_ranges(session, count, seen=None):
    """Merged sessions keep original clocks; require monotonicity within each source."""
    session = Path(session).resolve()
    seen = set() if seen is None else set(seen)
    if session in seen:
        raise ValueError(f'Cyclic source Session metadata: {session}')
    seen.add(session)
    metadata = read_metadata(session) if (session/'session.yaml').is_file() else {}
    sources = metadata.get('source_sessions')
    if not sources:
        return [(0, count)]
    result, cursor = [], 0
    for source in sources.values():
        if not source['aligned']:
            continue
        start, size = source['first_keyframe'], source['keyframes']
        if start != cursor or size < 1 or start+size > count:
            raise ValueError(f'Invalid source frame ranges in {session}')
        path = Path(source['session_dir'])
        if not path.is_absolute():
            path = session/path
        for a,b in timestamp_ranges(path, size, seen):
            result.append((start+a,start+b))
        cursor += size
    if cursor != count:
        raise ValueError(f'Source ranges do not cover {count} frames in {session}')
    return result


def make_map(destination, scans, poses, voxel):
    import open3d as o3d

    if not np.isfinite(voxel) or voxel <= 0:
        raise ValueError('map_voxel_size must be positive and finite')
    batches = []
    pending = []
    for scan, pose in zip(scans, poses):
        cloud = o3d.t.io.read_point_cloud(str(scan))
        if cloud.is_empty():
            raise ValueError(f'Empty or unreadable scan: {scan}')
        points = cloud.point.positions.numpy()
        keep = np.isfinite(points).all(axis=1)
        if not keep.any():
            raise ValueError(f'No finite scan points: {scan}')
        part = o3d.t.geometry.PointCloud(o3d.core.Tensor(
            (points[keep] @ pose[:, :3].T + pose[:, 3]).astype(np.float32)))
        intensity = cloud.point.intensity.numpy()[keep] if 'intensity' in cloud.point else np.zeros((len(part.point.positions), 1))
        part.point.intensity = o3d.core.Tensor(intensity.reshape(-1, 1).astype(np.float32))
        pending.append(part)
        if len(pending) == 128:
            batches.append(combine_clouds(pending).voxel_down_sample(voxel))
            pending.clear()
    if pending:
        batches.append(combine_clouds(pending).voxel_down_sample(voxel))
    merged = combine_clouds(batches).voxel_down_sample(voxel)
    if not o3d.t.io.write_point_cloud(str(destination), merged):
        raise RuntimeError(f'Cannot save map: {destination}')


def combine_clouds(clouds):
    import open3d as o3d

    return o3d.t.geometry.PointCloud({
        key: o3d.core.Tensor(np.concatenate([cloud.point[key].numpy() for cloud in clouds], axis=0))
        for key in ('positions', 'intensity')
    })


def export_session(output, entries, method, reference, *, phase='merge', copy_assets=False,
                   map_voxel=.2, map_source=None, layers=None, sampling=None,
                   diagnostics=None, graph_parameters=None):
    """Export aligned frames, keeping failed sources and frame ranges in the manifest."""
    aligned = [(name, entry) for name, entry in entries.items() if entry['aligned']]
    if not aligned or reference not in dict(aligned):
        raise ValueError('The reference Session has no aligned poses')
    source_metadata = [read_metadata(path) if (path / 'session.yaml').is_file() else {}
                       for path in (Path(entry['session_dir']) for _, entry in aligned)]
    copy_descriptors = {}
    for key, dirname, extension in [('scan_context', 'SCs', '.scd'), ('solid', 'SOLiDs', '.txt')]:
        geometry = source_metadata[0].get(key)
        if geometry and all(meta.get(key) == geometry for meta in source_metadata):
            copy_descriptors[dirname] = (key, geometry, extension)
        elif any(meta.get(key) for meta in source_metadata):
            print(f'{dirname} omitted: incompatible descriptor geometry', flush=True)

    for directory in ['Scans', *copy_descriptors]:
        (output / directory).mkdir()
    poses, odometry, stamps, assets, sources = [], [], [], [], {}
    offset = 0
    for name, entry in entries.items():
        source = Path(entry['session_dir'])
        count = entry['keyframes']
        span = dict(session_dir=str(source), keyframes=count, aligned=bool(entry['aligned']),
                    constraints=entry.get('constraints'))
        sources[name] = span
        if not entry['aligned']:
            continue
        scans = scan_files(source)
        track = np.asarray(entry['trajectory']).reshape(-1, 12)
        raw_path = source / 'odom_poses.txt'
        raw = np.loadtxt(raw_path, ndmin=2) if raw_path.is_file() else None
        times = (source / 'times.txt').read_text().split()
        if track.shape != (count, 12) or not np.isfinite(track).all() or len(scans) != count or len(times) != count:
            raise ValueError(f'{source}: inconsistent aligned trajectory or frame data')
        if raw is not None and (raw.shape != track.shape or not np.isfinite(raw).all()):
            raise ValueError(f'{source}: inconsistent odometry')
        span['first_keyframe'] = offset
        poses.append(track)
        odometry.append(raw)
        stamps.extend(times)
        assets.extend(scans)
        for i, scan in enumerate(scans):
            stem = f'{offset + i:06d}'
            files = [(scan, output / 'Scans' / (stem + '.pcd'))]
            for dirname, (_, _, extension) in copy_descriptors.items():
                descriptor_dir = sc_directory(source) if dirname == 'SCs' else source / dirname
                files.append((descriptor_dir / (scan.stem + extension), output / dirname / (stem + extension)))
            for src, dst in files:
                if not src.is_file():
                    raise ValueError(f'Missing frame data: {src}')
                if copy_assets:
                    shutil.copyfile(src, dst)
                else:
                    dst.symlink_to(src.resolve())
        offset += count

    poses = np.concatenate(poses)
    np.savetxt(output / 'optimized_poses.txt', poses, fmt='%.17g')
    if all(track is not None for track in odometry):
        np.savetxt(output / 'odom_poses.txt', np.concatenate(odometry), fmt='%.17g')
    (output / 'times.txt').write_text('\n'.join(stamps) + '\n')
    from .posegraph import write_session_graph
    graph = write_session_graph(output, entries, reference, diagnostics=diagnostics,
                                parameters=graph_parameters)
    map_path = output / 'optimized_map.pcd'
    if map_source is None:
        make_map(map_path, assets, poses.reshape(-1, 3, 4), map_voxel)
    else:
        map_source.replace(map_path)
    metadata = dict(version=1, stage=phase, method=method, keyframes=offset,
                    scan_frame='sensor', descriptor_frame='sensor', scan_kind='single',
                    pose_convention='parent_from_sensor', frame='map',
                    reference_session=reference, source_sessions=sources,
                    map='optimized_map.pcd', posegraph=graph)
    metadata.update((key, geometry) for key, geometry, _ in copy_descriptors.values())
    if map_source is None:
        metadata['map_voxel_size'] = map_voxel
    if layers:
        metadata['layers'] = layers
    if sampling:
        metadata['sampling'] = sampling
    (output / 'session.yaml').write_text(yaml.safe_dump(metadata, sort_keys=False))
