"""Pipeline schematic (route) files: loading and validation (no ROS).

A route is the ordered centerline of a pipe, i.e. the centre of its cross-section,
as 3D points in metres. It describes the pipe, not where the ROV should go; the
ROV path is derived from it in inspection_path.py.

YAML:
    format: rov_pipeline_route/1
    frame_id: world        # Gazebo world: ENU, x east, y north, z UP; surface z = 0
    units: m
    pipe_diameter: 0.30
    centerline:
      - [-2.0, 0.0, -9.85]
      - [18.0, 0.0, -9.85]

CSV (same content):
    # frame_id: world
    # pipe_diameter: 0.30
    x,y,z
    -2.0,0.0,-9.85
    18.0,0.0,-9.85
"""

import csv
import math
import os
from dataclasses import dataclass

import numpy as np
import yaml

FORMAT = 'rov_pipeline_route/1'


@dataclass
class Route:
    frame_id: str
    pipe_diameter: float
    centerline: np.ndarray      # (N, 3) world points [m]
    name: str = ''


def parse_route(data, name=''):
    """Build a Route from a dict with the YAML keys (raises ValueError)."""
    if not isinstance(data, dict):
        raise ValueError('route file must contain a mapping')
    fmt = data.get('format', FORMAT)
    if fmt != FORMAT:
        raise ValueError(f'unsupported route format {fmt!r}, expected {FORMAT!r}')
    if data.get('units', 'm') != 'm':
        raise ValueError('route units must be m')
    frame_id = str(data.get('frame_id') or '').strip()
    if not frame_id:
        raise ValueError('route has no frame_id')
    if 'pipe_diameter' not in data:
        raise ValueError('route has no pipe_diameter')
    diameter = float(data['pipe_diameter'])
    try:
        points = np.array(data.get('centerline') or [], dtype=float)
    except (TypeError, ValueError):
        raise ValueError('centerline must be a list of [x, y, z] points') from None
    if points.ndim != 2 or points.shape[1] != 3:
        raise ValueError('centerline must be a list of [x, y, z] points')
    return Route(frame_id, diameter, points, name)


def read_csv(path):
    meta, rows = {}, []
    with open(path, newline='') as f:
        lines = [ln for ln in f if ln.strip()]
    data_lines = []
    for ln in lines:
        if ln.lstrip().startswith('#'):
            key, sep, value = ln.lstrip()[1:].partition(':')
            if sep:
                meta[key.strip()] = value.strip()
        else:
            data_lines.append(ln)
    reader = csv.reader(data_lines)
    header = [h.strip() for h in next(reader, [])]
    if header != ['x', 'y', 'z']:
        raise ValueError(f'CSV header must be x,y,z, got {",".join(header)}')
    for row in reader:
        rows.append([float(v) for v in row])
    data = {'frame_id': meta.get('frame_id'), 'units': meta.get('units', 'm'),
            'centerline': rows}
    if 'pipe_diameter' in meta:
        data['pipe_diameter'] = float(meta['pipe_diameter'])
    if 'format' in meta:
        data['format'] = meta['format']
    return data


def load_route(path):
    """Load and validate a .yaml/.yml or .csv route file."""
    name = os.path.splitext(os.path.basename(path))[0]
    ext = os.path.splitext(path)[1].lower()
    if ext in ('.yaml', '.yml'):
        with open(path, 'r') as f:
            data = yaml.safe_load(f)
    elif ext == '.csv':
        data = read_csv(path)
    else:
        raise ValueError(f'unknown route file type {ext!r} (use .yaml or .csv)')
    route = parse_route(data, name)
    validate_route(route)
    return route


def validate_route(route, geofence=18.0, min_segment=0.2):
    """Checks that do not depend on the vehicle: point count, finiteness,
    segment length, pipe size and the horizontal geofence |x|, |y| <= geofence."""
    p = route.centerline
    if len(p) < 2:
        raise ValueError('route needs at least two centerline points')
    if not np.all(np.isfinite(p)):
        raise ValueError('route contains non-finite coordinates')
    if not (math.isfinite(route.pipe_diameter) and route.pipe_diameter > 0.0):
        raise ValueError('pipe_diameter must be positive')
    lengths = np.linalg.norm(np.diff(p, axis=0), axis=1)
    if np.any(lengths < min_segment):
        i = int(np.argmin(lengths))
        raise ValueError(f'segment {i} is {lengths[i]:.3f} m long (minimum {min_segment} m)')
    outside = np.nonzero(np.max(np.abs(p[:, :2]), axis=1) > geofence)[0]
    if outside.size:
        raise ValueError(f'point {outside[0]} {p[outside[0]].tolist()} is outside the '
                         f'geofence |x|, |y| <= {geofence} m')
    return route
