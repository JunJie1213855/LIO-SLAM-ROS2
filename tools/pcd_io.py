def pcd_points(path):
    """Read the PCD point count without loading the point data."""
    with path.open('rb') as stream:
        for line in stream:
            if line.startswith(b'POINTS '):
                return int(line.split()[1])
            if line.startswith(b'DATA '):
                break
    raise ValueError(f'Invalid PCD header: {path}')
