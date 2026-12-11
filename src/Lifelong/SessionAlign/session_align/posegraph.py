"""Export sensor-frame graphs with contiguous merged IDs, including merge factors."""
import csv
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation


def matrix_pose(values):
    matrix = np.eye(4)
    matrix[:3] = np.asarray(values, dtype=float).reshape(3, 4)
    rotation = matrix[:3, :3]
    if (not np.isfinite(matrix).all() or
            not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-5) or
            not np.isclose(np.linalg.det(rotation), 1., atol=1e-5)):
        raise ValueError('Invalid pose for graph export')
    return matrix


def pose_fields(matrix):
    return [*matrix[:3, 3], *Rotation.from_matrix(matrix[:3, :3]).as_quat()]


def information(parameters):
    trans = float(parameters.get('loop_sigma_trans', .5))
    rot = np.deg2rad(float(parameters.get('loop_sigma_rot_deg', 3.)))
    if not np.isfinite([trans, rot]).all() or min(trans, rot) <= 0:
        raise ValueError('Graph sigmas must be positive and finite')
    matrix = np.diag([1/trans**2]*3 + [1/rot**2]*3)
    return matrix[np.triu_indices(6)].tolist()


def write_session_graph(output, entries, reference, *, diagnostics=None, parameters=None):
    """Keep input measurements; old diagnostics can only reconstruct merge factors."""
    spans, poses, lines = {}, [], []
    for name, entry in entries.items():
        if not entry['aligned']:
            continue
        track = np.asarray(entry['trajectory']).reshape(-1, 12)
        if len(track) != entry['keyframes']:
            raise ValueError(f'{name}: graph trajectory count mismatch')
        offset = len(poses)
        spans[name] = (offset, len(track))
        for row in track:
            matrix = matrix_pose(row)
            lines.append('VERTEX_SE3:QUAT ' + str(len(poses)) + ' ' +
                         ' '.join(format(v, '.17g') for v in pose_fields(matrix)))
            poses.append(matrix)
    if reference not in spans:
        raise ValueError('Graph reference must be an aligned source')
    info = information(parameters or {})
    source_edges = merge_edges = reconstructed = anchors = 0
    def edge(a, b, matrix, values):
        lines.append(f'EDGE_SE3:QUAT {a} {b} ' +
                     ' '.join(format(v, '.17g') for v in [*pose_fields(matrix), *values]))
    for name, entry in entries.items():
        if name not in spans:
            continue
        offset, count = spans[name]
        source = Path(entry['session_dir'])
        graph = next((source / f for f in ('posegraph.g2o', 'singlesession_posegraph.g2o')
                      if (source / f).is_file()), None)
        if graph:
            vertices = []
            edges = []
            for line in graph.read_text().splitlines():
                fields = line.split()
                if fields and fields[0] == 'VERTEX_SE3:QUAT':
                    vertices.append(int(fields[1]))
                elif fields and fields[0] == 'EDGE_SE3:QUAT':
                    if len(fields) != 31 or not np.isfinite(np.asarray(fields[3:],float)).all():
                        raise ValueError(f'Invalid graph edge in {graph}')
                    a, b = map(int, fields[1:3])
                    if not (0 <= a < count and 0 <= b < count):
                        raise ValueError(f'Out-of-range graph edge in {graph}')
                    # Retain measurement and information verbatim; change only IDs.
                    edges.append(f'EDGE_SE3:QUAT {a+offset} {b+offset} ' + ' '.join(fields[3:]))
            if sorted(vertices) != list(range(count)):
                raise ValueError(f'Graph vertices do not match source frames: {graph}')
            lines.extend(edges); source_edges += len(edges)
        else:
            # Map-update backends can export scans/poses without a native graph.
            lines.append(f'# reconstructed source chain: {name}')
            for i in range(count-1):
                a = offset+i
                edge(a, a+1, np.linalg.inv(poses[a]) @ poses[a+1], info)
                source_edges += 1

    connected = {reference}
    report = Path(diagnostics) / 'inter_session_loops.csv' if diagnostics else None
    if report and report.is_file():
        with report.open() as stream:
            for row in csv.DictReader(stream):
                if row.get('inlier', '').lower() not in ('1', 'true'):
                    continue
                name = row['query_session']
                if name not in spans:
                    continue
                ro, rn = spans[reference]; qo, qn = spans[name]
                a, b = int(row['central_kf']), int(row['query_kf'])
                if not (0 <= a < rn and 0 <= b < qn):
                    raise ValueError('Cross-session edge frame IDs out of range')
                a += ro; b += qo
                keys = ('tx','ty','tz','qx','qy','qz','qw')
                if all(row.get(k) not in (None, '') for k in keys):
                    values = np.asarray([float(row[k]) for k in keys])
                    if not np.isfinite(values).all() or np.linalg.norm(values[3:]) < 1e-12:
                        raise ValueError('Invalid cross-session measurement')
                    matrix = np.eye(4)
                    matrix[:3,:3] = Rotation.from_quat(values[3:]).as_matrix()
                    matrix[:3,3] = values[:3]
                else:
                    matrix = np.linalg.inv(poses[a]) @ poses[b]
                    reconstructed += 1
                edge(a,b,matrix,info); merge_edges += 1; connected.add(name)
    for name, (offset, _) in spans.items():
        if name not in connected:
            # Preserve alignment for backends that expose no measured loop factors.
            a = spans[reference][0]
            lines.append(f'# reconstructed alignment anchor: {reference} -> {name}')
            edge(a,offset,np.linalg.inv(poses[a]) @ poses[offset],info)
            anchors += 1
    header = [f'# reconstructed inter-session measurements: {reconstructed}',
              f'# reconstructed alignment anchors: {anchors}']
    destination = Path(output) / 'posegraph.g2o'
    if destination.exists():
        raise ValueError(f'Refusing to overwrite graph: {destination}')
    temporary = destination.with_suffix('.g2o.tmp')
    with temporary.open('x') as stream:
        stream.write('\n'.join([*header, *lines])+'\n')
    temporary.replace(destination)
    return dict(file='posegraph.g2o', vertices=len(poses), source_edges=source_edges,
                inter_session_edges=merge_edges, reconstructed_inter_session_edges=reconstructed,
                reconstructed_alignment_anchors=anchors)


def repair_merged_graph(session, *, parameters=None):
    """Recover a missing graph in an existing merged result without rebuilding its map."""
    import yaml
    session = Path(session).resolve()
    metadata = yaml.safe_load((session/'session.yaml').read_text())
    poses = np.loadtxt(session/'optimized_poses.txt', ndmin=2)
    if poses.shape != (metadata['keyframes'],12):
        raise ValueError('Merged pose count does not match metadata')
    entries = {}
    cursor = 0
    for name, source in metadata['source_sessions'].items():
        entry = dict(source)
        if source['aligned']:
            start, count = source['first_keyframe'], source['keyframes']
            if start != cursor:
                raise ValueError('Noncontiguous merged source ranges')
            entry['trajectory'] = poses[start:start+count]
            cursor += count
        entries[name] = entry
    if cursor != len(poses):
        raise ValueError('Source ranges do not cover all merged poses')
    return write_session_graph(session, entries, metadata['reference_session'],
                               diagnostics=session/'diagnostics', parameters=parameters)
