#!/usr/bin/env python3
"""Display exported HBA/Ada-HBA regions, colored by membership."""
import argparse
import json
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('result', type=Path, help='Uni-BA result or hierarchy directory')
    parser.add_argument('--level', type=int, default=0)
    parser.add_argument('--all-levels', action='store_true', help='Overlay all hierarchy levels')
    parser.add_argument('--color-by', choices=['region', 'level'], default='region')
    parser.add_argument('--list', action='store_true', help='Print level counts without opening a viewer')
    args = parser.parse_args()
    directory = args.result if (args.result / 'regions.json').exists() else args.result / 'hierarchy'
    manifest = json.loads((directory / 'regions.json').read_text())
    levels = sorted({region['level'] for region in manifest['regions']})
    if args.list:
        for level in levels:
            regions = [r for r in manifest['regions'] if r['level'] == level]
            print(f'level={level} regions={len(regions)} frames={sum(len(r["frames"]) for r in regions)}')
        return
    selected = [r for r in manifest['regions'] if args.all_levels or r['level'] == args.level]
    if not selected:
        parser.error(f'No regions at level {args.level}, available levels {levels}')
    import open3d as o3d
    clouds = []
    for region in selected:
        cloud = o3d.io.read_point_cloud(str(directory / region['cloud']))
        color = region.get('level_color_rgb', region['color_rgb']) if args.color_by == 'level' else region['color_rgb']
        cloud.paint_uniform_color([component / 255. for component in color])
        clouds.append(cloud)
    o3d.visualization.draw_geometries(clouds, window_name=f'Uni-BA regions, level {args.level}')


if __name__ == '__main__':
    main()
