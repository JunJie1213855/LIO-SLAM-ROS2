#!/usr/bin/env python3
"""Legacy command-line entry point for map updates and BA."""
import argparse
from contextlib import contextmanager
from pathlib import Path
import subprocess
import sys
import tempfile

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/Lifelong/SessionAlign'))
from session_align.workflow import refine, update, write_preview_status


def open_viewer(script, option, output):
    viewer = Path(__file__).resolve().with_name(script)
    result = subprocess.run([sys.executable, str(viewer), option, str(output)])
    if result.returncode:
        raise RuntimeError(f'Result saved to {output}; viewer exited with status {result.returncode}')


@contextmanager
def ba_preview(mode, output):
    if mode != 'live':
        yield None
        return
    with tempfile.TemporaryDirectory(prefix='ba-preview-') as temporary:
        directory = Path(temporary)
        write_preview_status(directory, 'Starting BALM2')
        viewer = Path(__file__).resolve().with_name('view_ba.py')
        process = subprocess.Popen([sys.executable, str(viewer), '--live', str(directory)])
        try:
            yield directory
            write_preview_status(directory, 'Complete. Final map saved.')
            if process.wait():
                raise RuntimeError(f'Result saved to {output}; live viewer failed')
        finally:
            if process.poll() is None:
                process.terminate()
                process.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    subcommands = parser.add_subparsers(dest='command', required=True)
    u = subcommands.add_parser('update', help='Run Removert using alignment.yaml')
    u.add_argument('--alignment', type=Path, required=True)
    u.add_argument('--query', help='Query session name; required when the alignment has several')
    u.add_argument('--params-file', type=Path, help='Override the installed Removert ROS YAML')
    u.add_argument('--output', type=Path, required=True)
    u.add_argument('--view', action='store_true', help='Open the layer viewer after saving the update')
    b = subcommands.add_parser('ba', help='Run BA using update.yaml and rebuild the updated map')
    b.add_argument('--update', type=Path, required=True)
    b.add_argument('--method', choices=['hba', 'balm2'], required=True)
    b.add_argument('--output', type=Path, required=True)
    b.add_argument('--stride', type=int, default=1)
    b.add_argument('--min-points', type=int, default=1,
                   help='Exclude stable scans with fewer original observations')
    b.add_argument('--hba-layers', type=int, default=2)
    b.add_argument('--threads', type=int, default=4)
    b.add_argument('--voxel', type=float, default=2.0, help='BALM2 association voxel size')
    b.add_argument('--view', nargs='?', const='after', choices=('live', 'after'),
                   help='View BALM2 iterations live, or compare results after saving (default when passed alone)')
    args = parser.parse_args()
    if args.command == 'ba' and (args.stride < 1 or args.min_points < 1 or
                                args.threads < 1 or args.hba_layers < 2 or
                                not np.isfinite(args.voxel) or args.voxel <= 0):
        parser.error('Invalid BA stride, layer count, thread count or voxel size')
    if args.command == 'ba' and args.view == 'live' and args.method != 'balm2':
        parser.error('--view live currently requires --method balm2; use --view after for HBA')
    try:
        if args.command == 'update':
            update(args)
            if args.view:
                open_viewer('view_removert.py', '--update', args.output.resolve())
        else:
            with ba_preview(args.view, args.output.resolve()) as preview:
                refine(args, preview)
            if args.view == 'after':
                open_viewer('view_ba.py', '--ba', args.output.resolve())
    except (OSError, KeyError, TypeError, ValueError, RuntimeError,
            subprocess.CalledProcessError, yaml.YAMLError) as error:
        parser.exit(1, f'Session map processing failed: {error}\n')


if __name__ == '__main__':
    main()
