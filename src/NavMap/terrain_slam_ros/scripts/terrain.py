"""Gravity-aligned per-scan projection. Coordinates are relative to the sensor."""
import numpy as np


def project(points, cfg):
    cell = cfg['resolution']
    n = int(np.ceil(cfg['max_range'] / cell))
    sectors = cfg['ground_sectors']
    beams = cfg['scan_bins']
    x, y, z = points.T
    distance = np.hypot(x, y)
    keep = (np.isfinite(points).all(axis=1) & (distance >= cfg['min_range'])
            & (distance < cfg['max_range']))
    x, y, z, distance = (a[keep] for a in (x, y, z, distance))
    azimuth = (np.arctan2(y, x) + np.pi) / (2 * np.pi)
    sector = np.floor(azimuth * sectors).astype(int) % sectors
    radial = (distance / cell).astype(int)
    lowest = np.full((n, sectors), np.inf)
    np.minimum.at(lowest, (radial, sector), z)

    # Follow the observed lower surface outwards. Predict the next height from
    # the previous grade, separating abrupt steps from sustained steep terrain.
    floor = np.full_like(lowest, np.nan)
    blocked = np.zeros_like(lowest, dtype=bool)
    previous = np.full(sectors, -cfg['sensor_height'])
    grade = np.zeros(sectors)
    last = np.full(sectors, -1)
    active = np.ones(sectors, dtype=bool)
    limit = np.tan(np.deg2rad(cfg['max_slope_deg']))
    # Validate a sloped initial seed against the next observed sample. Reject
    # isolated high returns that lack a continuation back to the sensor foot.
    for i, height in enumerate(lowest):
        if not active.any():
            break
        first = last < 0
        dr = (i - last) * cell
        active &= np.where(first, (i + 0.5) * cell <= cfg['seed_radius'],
                           dr <= cfg['max_ground_gap'])
        seen = active & np.isfinite(height)
        if not seen.any():
            continue
        dz = height - previous
        slope = dz / dr
        jump = np.abs(dz - grade * dr) > cfg['max_step']
        # A raised first return alone cannot establish a ramp.
        jump[first] = np.abs(dz[first]) > cfg['seed_tolerance']
        seed = seen & first & jump
        if seed.any() and i+1 < n:
            gradient = dz[seed] / ((i+0.5) * cell)
            residual = lowest[i+1, seed] - height[seed] - gradient * cell
            supported = (np.abs(residual) <= cfg['seed_fit_error']) & (
                np.abs(gradient) <= np.tan(np.deg2rad(cfg['ground_model_deg'])))
            jump[seed] = ~supported
            slope[seed] = gradient
        step = seen & jump
        blocked[i] = step | (seen & (~first | seed) & (np.abs(slope) > limit))
        ground = seen & ~step
        floor[i, ground] = height[ground]
        grade[ground] = np.where((first & ~seed)[ground], 0., slope[ground])
        previous[ground] = height[ground]
        last[ground] = i
        active &= ~step

    # Cross-slope can exceed the vehicle limit even on a level radial profile.
    # Compare neighboring observed sectors at the same distance.
    with np.errstate(invalid='ignore'):
        cross_rise = np.abs(floor - np.roll(floor, 1, axis=1))
    spacing = (np.arange(n)[:, None] + 0.5) * cell * 2*np.sin(np.pi/sectors)
    cross_block = cross_rise > np.maximum(cfg['max_step'], limit * spacing)
    blocked |= cross_block | np.roll(cross_block, -1, axis=1)
    local = floor[radial, sector]
    known = np.isfinite(local)
    relative = z - np.where(known, local, -cfg['sensor_height'])
    obstacle = (relative >= cfg['obstacle_min']) & (relative <= cfg['clearance'])
    # Use a nominal height band for scan matching where the ground is unseen.
    # A fallback return never supplies evidence of traversable ground.
    # Restrict the fallback to sectors without a ground track. After a crest
    # or a gap the continuation of an uphill surface could enter the slice.
    fallback = ((last[sector] < 0) & cfg['allow_height_slice'] &
                (z >= cfg['slice_min_z']) & (z <= cfg['slice_max_z']))
    hit = (known & obstacle) | fallback | (blocked[radial, sector] & ~known & obstacle)
    bins = np.rint(azimuth * beams).astype(int) % beams
    ranges = np.full(beams, np.inf, dtype=np.float32)
    np.minimum.at(ranges, bins[hit], distance[hit])
    # Only observed ground before the closest return can contribute free cells.
    visible = distance <= ranges[bins] + 1e-5
    grid = np.full((2*n+1, 2*n+1), -1, dtype=np.int8)
    ix = np.rint(x / cell).astype(int) + n
    iy = np.rint(y / cell).astype(int) + n
    free = known & visible & (relative < cfg['obstacle_min'])
    grid[iy[free], ix[free]] = 0
    unsafe = visible & (hit | blocked[radial, sector])
    grid[iy[unsafe], ix[unsafe]] = 100
    return ranges, grid
