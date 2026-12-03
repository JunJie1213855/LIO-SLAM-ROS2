#!/usr/bin/env python3
"""Adapt export_superlio.py world-frame XYZ exports to LAMM's two-session input."""
import argparse
from decimal import Decimal
import json
from pathlib import Path
import shutil
import tempfile

import numpy as np


def read_xyz(path):
    with path.open('rb') as stream:
        header = {}
        while True:
            raw = stream.readline()
            if not raw:
                raise ValueError(f'Missing PCD data header: {path}')
            line = raw.decode('ascii').strip()
            if not line or line.startswith('#'):
                continue
            key, *values = line.split()
            header[key] = values
            if key == 'DATA':
                break
        expected = {'FIELDS': ['x', 'y', 'z'], 'SIZE': ['4', '4', '4'],
                    'TYPE': ['F', 'F', 'F'], 'COUNT': ['1', '1', '1'], 'DATA': ['binary']}
        if any(header.get(key) != value for key, value in expected.items()):
            raise ValueError(f'Expected binary float32 XYZ from export_superlio.py: {path}')
        count = int(header['POINTS'][0])
        raw = stream.read()
        if len(raw) != count * 12 or count < 1:
            raise ValueError(f'Invalid PCD point count: {path}')
        points = np.frombuffer(raw, dtype='<f4').reshape(count, 3)
        if not np.isfinite(points).all():
            raise ValueError(f'Nonfinite points: {path}')
        return points


def prepare(source, output):
    if output.exists():
        raise ValueError(f'Refusing to overwrite existing output: {output}')
    output.parent.mkdir(parents=True, exist_ok=True)
    temporary = Path(tempfile.mkdtemp(prefix=output.name + '.partial-', dir=output.parent))
    report = {'source': str(source), 'point_frame': 'map', 'is_body': False,
              'intensity': 'zero-filled; not measured reflectivity',
              'truth_directory': 'timestamp carrier copied from estimated poses; NOT ground truth',
              'sessions': []}
    try:
        (temporary / 'truth').mkdir()
        for session, name in enumerate(('firstpart_export', 'secondpart_export')):
            directory = source / name
            manifest = json.loads((directory / 'export_manifest.json').read_text())
            if manifest.get('frame') != 'map' or manifest.get('pose_frame') != 'imu':
                raise ValueError(f'Unexpected frame convention: {directory}')
            lines = [line.split() for line in (directory / 'poses.txt').read_text().splitlines() if line.strip()]
            frames = manifest['frames']
            if len(lines) != len(frames) or len(lines) != manifest['exported']:
                raise ValueError(f'Mismatched manifest/pose counts: {directory}')
            (temporary / str(session)).mkdir()
            poses, timestamps, total = [], [], 0
            previous = None
            for index, (pose, frame) in enumerate(zip(lines, frames), start=1):
                stamp_ns = int(frame['stamp_ns'])
                if len(pose) != 8 or Decimal(pose[0]) * 1000000000 != stamp_ns:
                    raise ValueError(f'Pose/manifest timestamp mismatch at {directory}, frame {index}')
                numeric = np.asarray(pose[1:], dtype=float)
                if not np.isfinite(numeric).all() or not np.isclose(np.linalg.norm(numeric[3:]), 1.0, atol=1e-6):
                    raise ValueError(f'Invalid pose at {directory}, frame {index}')
                if previous is not None and stamp_ns <= previous:
                    raise ValueError(f'Timestamps must increase: {directory}')
                previous = stamp_ns
                filename = frame['file']
                if Path(filename).name != filename:
                    raise ValueError('PCD filename must be a basename')
                xyz = read_xyz(directory / 'clouds' / filename)
                points = np.zeros((len(xyz), 4), dtype='<f4')
                points[:, :3] = xyz
                header = ('# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\n'
                          'SIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n'
                          f'WIDTH {len(points)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
                          f'POINTS {len(points)}\nDATA binary\n')
                with (temporary / str(session) / f'{index}.pcd').open('wb') as stream:
                    stream.write(header.encode('ascii'))
                    stream.write(points.tobytes())
                poses.append(' '.join(pose) + '\n')
                timestamps.append(str(stamp_ns) + ' ' + ' '.join(pose[1:]) + '\n')
                total += len(points)
            (temporary / f'{session}.txt').write_text(''.join(poses))
            (temporary / 'truth' / f'{session}.txt').write_text(''.join(timestamps))
            report['sessions'].append({'id': session, 'source': name, 'frames': len(lines), 'points': total})
        (temporary / 'preparation.json').write_text(json.dumps(report, indent=2) + '\n')
        temporary.rename(output)
    except BaseException:
        shutil.rmtree(temporary)
        raise
    print(json.dumps({'output': str(output), **report}, indent=2))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    prepare(args.input.resolve(), args.output.resolve())
