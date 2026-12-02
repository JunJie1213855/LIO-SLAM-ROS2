#!/usr/bin/env python3
"""Convert SOLiD local scans and aligned TUM trajectories to HBA/BALM2 inputs."""

import argparse
import json
from pathlib import Path
import shutil
import tempfile

import numpy as np
from scipy.spatial.transform import Rotation


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, required=True,
                        help='包含各 session 子目录的 SOLiD 输出根目录')
    parser.add_argument('--output', type=Path, required=True,
                        help='新建的 BA 输出目录（不能已存在）')
    parser.add_argument('--aligned-dir', type=Path,
                        help='对齐轨迹目录，默认 INPUT/aligned')
    parser.add_argument('--sessions', nargs='+', metavar='NAME',
                        help='session 名称及顺序；默认按名称读取全部 *_aligned_tum.txt')
    parser.add_argument('--format', choices=('both', 'hba', 'balm2'), default='both',
                        help='输出格式，默认 both；分别放在 OUTPUT/hba、OUTPUT/balm')
    parser.add_argument('--order', choices=('session', 'timestamp'), default='session',
                        help='默认按 session 拼接；timestamp 仅适合共享时间基准的会话')
    return parser.parse_args()


def load_frames(root, aligned, names, order):
    if not aligned.is_dir():
        raise ValueError(f'对齐轨迹目录不存在：{aligned}')
    if names is None:
        names = sorted(p.name.removesuffix('_aligned_tum.txt')
                       for p in aligned.glob('*_aligned_tum.txt'))
    if not names or len(names) != len(set(names)):
        raise ValueError('未找到对齐轨迹，或 session 名称重复')
    frames = []
    for name in names:
        if Path(name).name != name or name in ('.', '..'):
            raise ValueError(f'session 必须为目录名称：{name}')
        session = root / name
        poses = np.loadtxt(aligned / f'{name}_aligned_tum.txt', ndmin=2)
        times = np.loadtxt(session / 'times.txt', ndmin=1)
        if times.ndim != 1 or not times.size or not np.isfinite(times).all():
            raise ValueError(f'{name}: times.txt 必须为非空、有限的时间戳序列')
        if poses.shape != (len(times), 8) or not np.isfinite(poses).all():
            raise ValueError(f'{name}: 位姿无效或帧数不符（需要 N×8 TUM）')
        if not np.allclose(poses[:, 0], times, rtol=0, atol=1e-5):
            raise ValueError(f'{name}: 对齐轨迹与 session 时间戳不一致')
        # Validate every quaternion before creating any output.
        rotations = Rotation.from_quat(poses[:, 4:8])
        for i, row in enumerate(poses):
            scan = session / 'Scans' / f'{i:06d}.pcd'
            if not scan.is_file():
                raise FileNotFoundError(scan)
            frames.append((float(row[0]), name, i, scan, row[1:4], rotations[i]))
    if order == 'timestamp':
        frames.sort(key=lambda f: (f[0], f[1], f[2]))
    return frames


def export(args):
    root = args.input.expanduser().resolve()
    aligned = (args.aligned_dir.expanduser().resolve() if args.aligned_dir
               else root / 'aligned')
    frames = load_frames(root, aligned, args.sessions, args.order)
    export_frames(frames, args.output.expanduser().absolute(), args.format)


def export_frames(frames, output, output_format):
    """Save local scans and ordered (stamp, session, id, scan, xyz, rotation) records."""
    if output.exists() or output.is_symlink():
        raise ValueError(f'请使用新的输出目录：{output}')
    output.parent.mkdir(parents=True, exist_ok=True)
    # Stage beside the destination; failed conversions leave no partial BA folder.
    with tempfile.TemporaryDirectory(prefix=f'.{output.name}-', dir=output.parent) as tmp:
        stage = Path(tmp)
        hba = stage / 'hba'
        balm = stage / 'balm/datas/benchmark_realworld'
        if output_format in ('both', 'hba'):
            (hba / 'pcd').mkdir(parents=True)
        if output_format in ('both', 'balm2'):
            balm.mkdir(parents=True)
        hba_poses, balm_matrices, manifest = [], [], []
        for index, (stamp, name, frame, scan, xyz, rotation) in enumerate(frames):
            qx, qy, qz, qw = rotation.as_quat()
            if output_format in ('both', 'hba'):
                hba_poses.append([*xyz, qw, qx, qy, qz])
                shutil.copy2(scan, hba / 'pcd' / f'{index:06d}.pcd')
            if output_format in ('both', 'balm2'):
                transform = np.eye(4)
                transform[:3, :3] = rotation.as_matrix()
                transform[:3, 3] = xyz
                # BALM2's real-world reader stores the timestamp at (3, 3).
                transform[3, 3] = stamp
                balm_matrices.append(transform)
                shutil.copy2(scan, balm / f'full{index}.pcd')
            manifest.append(dict(index=index, session=name, frame=frame, stamp=stamp))
        if hba_poses:
            np.savetxt(hba / 'pose.json', hba_poses, fmt='%.17g')
            shutil.copy2(hba / 'pose.json', hba / 'pose_initial.json')
        if balm_matrices:
            np.savetxt(balm / 'alidarPose.csv', np.vstack(balm_matrices),
                       delimiter=',', fmt='%.17g')
        (stage / 'frame_manifest.json').write_text(
            json.dumps(manifest, indent=2) + '\n', encoding='utf-8')
        # Recheck before publishing, so a pre-existing output is never reused.
        if output.exists() or output.is_symlink():
            raise ValueError(f'输出目录已存在：{output}')
        stage.rename(output)
    print(f'已导出 {len(frames)} 帧：{output}')


def main():
    args = parse_args()
    try:
        export(args)
    except (OSError, ValueError) as exc:
        raise SystemExit(f'转换失败：{exc}') from exc


if __name__ == '__main__':
    main()
