"""Configuration for the offline ROS launch entry points."""
from argparse import Namespace
from pathlib import Path
from math import isfinite

import yaml


def stage_config(stage, filename):
    filename = Path(filename).expanduser().resolve()
    data = yaml.safe_load(filename.read_text())
    if not isinstance(data, dict):
        raise ValueError(f'{filename}: expected a YAML mapping')

    def path(key):
        value = data[key]
        if not isinstance(value, str) or not value.strip():
            raise ValueError(f'{filename}: expected a path for {key}')
        return (filename.parent / Path(value).expanduser()).resolve()

    output = path('output_dir')
    if stage == 'align':
        return Namespace(output=output)
    if stage == 'update':
        parameters = data.get('algorithm_parameters', {})
        if not isinstance(parameters, dict) or any(not isinstance(key, str) for key in parameters):
            raise ValueError(f'{filename}: expected a mapping for algorithm_parameters')
        return Namespace(output=output, alignment=path('session' if 'session' in data else 'alignment'),
                         copy_assets=data.get('copy_assets', False), query=data.get('query'),
                         params_file=path('params_file') if data.get('params_file') else None,
                         algorithm_parameters=parameters)
    method = data['method']
    visualization = data.get('visualization', 'after')
    if method not in ('balm2', 'hba') or visualization not in ('live', 'after'):
        raise ValueError('Expected method balm2/hba and visualization live/after')
    if visualization == 'live' and method != 'balm2':
        raise ValueError('Live iteration output requires BALM2')
    options = {}
    for key, default in dict(stride=1, min_points=1, hba_layers=2, threads=4).items():
        value = data.get(key, default)
        if type(value) is not int or value < (2 if key == 'hba_layers' else 1):
            raise ValueError(f'Invalid BA parameter {key}: {value}')
        options[key] = value
    voxel = data.get('voxel', 2.0)
    if type(voxel) not in (int, float) or not isfinite(voxel) or voxel <= 0:
        raise ValueError('voxel must be positive and finite')
    return Namespace(output=output, update=path('update'), method=method, voxel=float(voxel),
                     visualization=visualization, **options)
