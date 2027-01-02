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
        if 'method' not in data:
            raise ValueError(f'{filename}: method is required for update tasks')
        method = data['method']
        if method not in ('elitepp', 'm_detector', 'hmm_mos', 'erasor'):
            raise ValueError('Update method must be elitepp, m_detector, hmm_mos or erasor')
        if 'alignment' in data:
            raise ValueError('Use session or sessions; alignment manifests are no longer supported')
        sources = data.get('sessions')
        if sources is not None:
            if not isinstance(sources, list) or not sources:
                raise ValueError('sessions must be a nonempty list of directory paths')
            if 'session' in data:
                raise ValueError('Choose session or sessions, not both')
            if any(not isinstance(s, str) or not s.strip() for s in sources):
                raise ValueError('sessions must contain directory paths')
            sources = [(filename.parent / Path(s).expanduser()).resolve() for s in sources]
            session = None
        else:
            if 'session' not in data:
                raise ValueError('session or sessions is required for update tasks')
            session = path('session')
        if data.get('query'):
            raise ValueError('query is no longer supported; pass session or sessions')
        if method in ('hmm_mos', 'erasor') and data.get('params_file'):
            raise ValueError('HMM-MOS/ERASOR use algorithm_parameters or an OpenLMM algorithm_config directory')
        if method == 'elitepp' and (data.get('params_file') or data.get('algorithm_config')):
            raise ValueError('ELitePP uses algorithm_parameters, not params_file or algorithm_config')
        return Namespace(output=output, session=session, sessions=sources, method=method,
                         copy_assets=data.get('copy_assets', False),
                         params_file=path('params_file') if data.get('params_file') else None,
                         algorithm_config=path('algorithm_config') if data.get('algorithm_config') else None,
                         algorithm_parameters=parameters)
    method = data['method']
    if method == 'balm2':
        method = 'balm'
    visualization = data.get('visualization', 'after')
    if method not in ('balm', 'hba', 'ada_hba') or visualization not in ('live', 'after'):
        raise ValueError('Expected method balm/hba/ada_hba and visualization live/after')
    if visualization == 'live' and method != 'balm':
        raise ValueError('Live iteration output requires Uni-BA balm mode')
    options = {}
    for key, default in dict(stride=1, min_points=1, hba_layers=2, threads=4).items():
        value = data.get(key, default)
        if type(value) is not int or value < (2 if key == 'hba_layers' else 1):
            raise ValueError(f'Invalid BA parameter {key}: {value}')
        options[key] = value
    voxel = data.get('voxel', 2.0)
    if type(voxel) not in (int, float) or not isfinite(voxel) or voxel <= 0:
        raise ValueError('voxel must be positive and finite')
    parameters = data.get('algorithm_parameters', {})
    if not isinstance(parameters, dict) or any(not isinstance(key, str) for key in parameters):
        raise ValueError('algorithm_parameters must be a mapping with string keys')
    return Namespace(algorithm_parameters=parameters,
                     graph_file=path('graph_file') if data.get('graph_file') else None,
                     output=output, update=path('update'), method=method, voxel=float(voxel),
                     visualization=visualization, **options)
