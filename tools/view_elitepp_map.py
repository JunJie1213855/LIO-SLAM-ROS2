#!/usr/bin/env python3
"""View an ELitePP output session with retained/removed point overlays."""
import argparse
from pathlib import Path
import runpy
import sys
import tempfile

import numpy as np


def reconstruct_removed(directory):
    """Replay classification for old outputs; saved retained map remains authoritative."""
    from elitepp import session as io
    from elitepp.dor import classify, downsample_scans
    from elitepp.pipeline import load_config, previous_session, session_paths
    from elitepp.voxel_map import VoxelMap

    cfg = load_config(directory.parent / 'config.yaml')
    name = directory.name
    if name not in cfg['sessions']:
        raise ValueError(f'{name} is not listed in the saved config')
    # The original pipeline resolves relative paths against its working directory.
    # Do not guess that directory and silently load a different dataset.
    for key in ('dataset_dir', 'output_dir'):
        if not Path(cfg[key]).is_absolute():
            cfg[key] = str(Path(cfg[key]).resolve())
    paths = session_paths(cfg, name)
    if Path(paths['lifelong_map']).resolve() != directory / 'lifelong_map.pcd':
        raise ValueError('Saved output_dir does not resolve to the selected output. '
                         'Run from the original pipeline working directory.')
    np.random.seed(cfg['seed'])
    poses = io.load_poses(paths['poses'])
    scans = io.load_scans(Path(cfg['dataset_dir']) / name, poses)
    points = downsample_scans(scans, cfg['stats'].downsample_size)
    del scans
    prev = previous_session(cfg, name)
    if prev:
        previous = io.load_pcd(session_paths(cfg, prev)['lifelong_map']).astype(np.float32)
        points = np.concatenate([previous, points])
    print(f'Reconstructing {name}: classifying {len(points):,} candidate points...', flush=True)
    result = classify(points, VoxelMap.load(paths['lifelong_vrm']), cfg['classify'])
    saved = io.load_pcd(paths['lifelong_map'])
    kept = points[result.is_static]
    exact = kept.shape == saved.shape and np.allclose(kept, saved, rtol=0., atol=1e-4)
    if not exact:
        print(f'WARNING: reconstructed classification has {len(kept):,} retained points; '
              f'saved map has {len(saved):,}. Removed overlay is reconstructed, not an original '
              'deletion record. Saved pose precision, parameters or algorithm versions can affect replay.',
              flush=True)
    removed = points[~result.is_static]
    print(f'Saved retained: {len(saved):,}; removed this integration: {len(removed):,}', flush=True)
    return removed


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path, help='ELitePP output/session-C directory or its lifelong_map.pcd')
    parser.add_argument('--voxel-size', type=float, default=0., help='Display voxel size; default 0 loads all points')
    parser.add_argument('--point-size', type=float, default=2.)
    parser.add_argument('--alpha', type=float, default=1.)
    parser.add_argument('--color-by', choices=['layer', 'height'], default='layer')
    args = parser.parse_args()
    if not np.isfinite(args.voxel_size) or args.voxel_size < 0:
        parser.error('voxel size must be finite and nonnegative')
    if not np.isfinite(args.point_size) or not 1 <= args.point_size <= 8 or not np.isfinite(args.alpha) or not 0 <= args.alpha <= 1:
        parser.error('point size must be in [1, 8], alpha in [0, 1]')
    directory = args.output.expanduser().resolve()
    if directory.is_file():
        if directory.name != 'lifelong_map.pcd':
            parser.error('select lifelong_map.pcd or its parent output directory')
        directory = directory.parent
    try:
        if not (directory / 'lifelong_map.pcd').is_file():
            raise ValueError(f'Missing lifelong_map.pcd in {directory}')
        saved_removed = directory / 'lifelong_removed.pcd'
        reconstructed = not saved_removed.is_file()
        if reconstructed:
            removed = reconstruct_removed(directory)
        else:
            removed = None
        from elitepp import session as io
        from elitepp.pipeline import load_config, session_paths
        # Reuse the same desktop viewer, full-point loading and color controls as SessionAlign.
        sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/Lifelong/SessionAlign'))
        from core.global_map import desktop_environment
        desktop_environment()
        viewer = runpy.run_path(str(Path(__file__).resolve().parents[1] /
                                    'src/Lifelong/SessionAlign/scripts/session_view'))
        cfg = load_config(directory.parent / 'config.yaml')
        tracks = []
        colors = [(.1, .84, .98, 1.), (1., .52, .12, 1.), (.35, .88, .44, 1.)]
        for i, name in enumerate(cfg['sessions'][:cfg['sessions'].index(directory.name) + 1]):
            poses = Path(session_paths(cfg, name)['poses'])
            if poses.is_file():
                tracks.append(viewer['Track'](name, [], io.load_poses(poses)[:, :3], colors[i % len(colors)]))
        with tempfile.TemporaryDirectory(prefix='elitepp-view-') as temp:
            layers = [viewer['UpdateLayer']('Kept (green)', (directory / 'lifelong_map.pcd',), (.2, .85, .35, 1.))]
            if saved_removed.is_file():
                layers.append(viewer['UpdateLayer']('Removed this integration (red)', (saved_removed,), (1., .15, .15, 1.)))
            elif len(removed):
                path = Path(temp) / 'removed.pcd'
                io.save_pcd(path, removed)
                layers.append(viewer['UpdateLayer']('Removed RECONSTRUCTED (red)', (path,), (1., .15, .15, 1.)))
            viewer['show_maps'](tracks, layers, args.voxel_size, 1, args.point_size, args.alpha, args.color_by)
    except (ValueError, OSError, ImportError, RuntimeError) as exc:
        parser.exit(1, f'ELitePP viewer failed: {exc}\n')


if __name__ == '__main__':
    main()
