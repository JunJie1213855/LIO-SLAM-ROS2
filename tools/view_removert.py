#!/usr/bin/env python3
"""View saved Removert point clouds in the common map frame."""

import argparse
from dataclasses import dataclass
from math import isfinite
from pathlib import Path

from point_cloud_viewer import DisplayLayer, load_cloud, show_layers


@dataclass(frozen=True)
class Layer:
    name: str
    color: tuple
    files: tuple
    visible: bool = True
    point_size: float = 3.0


LAYERS = (
    Layer('Updated map', (0.53, 0.57, 0.63), ('updated_map.pcd',), point_size=1.5),
    Layer('HD', (0.83, 0.32, 1.00), ('central_sess_high_dyn.pcd', 'query_sess_high_dyn.pcd')),
    Layer('LD', (0.15, 0.65, 1.00), ('pd_map.pcd', 'nd_map.pcd'), visible=False),
    Layer('Strong PD', (0.22, 1.00, 0.43), ('strong_pd_map.pcd',)),
    Layer('Strong ND', (1.00, 0.23, 0.29), ('strong_nd_map.pcd',)),
    Layer('Weak PD', (1.00, 0.91, 0.26), ('weak_pd_map.pcd',)),
    Layer('Weak ND', (1.00, 0.55, 0.16), ('weak_nd_map.pcd',)),
)


def load_layers(directory, voxel):
    layers = []
    for layer in LAYERS:
        clouds = []
        missing = []
        for filename in layer.files:
            path = directory / filename
            if not path.is_file():
                missing.append(filename)
                continue
            cloud = load_cloud(path, voxel)
            if cloud is not None:
                clouds.append(cloud)
        count = sum(len(cloud.points) for cloud in clouds)
        if clouds:
            status = f'{count:,}' + (' · partial' if missing else '')
        else:
            status = 'Not exported' if len(missing) == len(layer.files) else 'Empty'
        layers.append(DisplayLayer(layer.name, layer.color, tuple(clouds), status,
                                   layer.visible, layer.point_size))
        unavailable = f' (not exported: {", ".join(missing)})' if missing else ''
        print(f'{layer.name}: {count:,} display points{unavailable}', flush=True)
    if not any(layer.geometries for layer in layers):
        raise ValueError(f'No nonempty Removert layers in {directory}')
    return layers


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--update', type=Path, required=True, help='Removert output directory or update.yaml')
    parser.add_argument('--voxel', type=float, default=0.10,
                        help='Display voxel size in meters (default: 0.10; 0 keeps all points)')
    parser.add_argument('--check-only', action='store_true', help='Load and report layers without a window')
    args = parser.parse_args()
    if not isfinite(args.voxel) or args.voxel < 0.0:
        parser.error('--voxel must be finite and nonnegative')
    try:
        directory = args.update.expanduser().resolve()
        if directory.is_file() and directory.name == 'update.yaml':
            directory = directory.parent
        if not directory.is_dir():
            raise ValueError(f'Removert output directory or update.yaml does not exist: {directory}')
        layers = load_layers(directory, args.voxel)
        if not args.check_only:
            show_layers('Removert | Change detection', layers)
    except (OSError, ValueError, RuntimeError) as error:
        parser.exit(1, f'Cannot view Removert output: {error}\n')


if __name__ == '__main__':
    main()
