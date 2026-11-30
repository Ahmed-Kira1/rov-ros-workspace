"""ROV inspection path derived from a pipe centerline (no ROS).

The camera looks forward and down (mount pitch theta, nose-down positive). With
the optical axis hitting the pipe top at slant distance s (the standoff):

    camera height above the pipe top   h_c = s sin(theta)
    ROV (CoM) height above the pipe top     altitude  = h_c - camera_z
    horizontal CoM -> aim point distance    lookahead = camera_x + s cos(theta)

Path vertex = centerline vertex + (pipe radius + altitude) up
                                + lateral_offset * horizontal left normal.
At corners the left normal is the bisector (miter) of the two segments.
With lead_in_out the start is moved back by `lookahead` along the first
segment and the end is shortened by `lookahead`, so the camera aim point,
not the vehicle, covers the pipe from its first to its last point.
"""

import math
from dataclasses import dataclass

import numpy as np


@dataclass
class CameraMount:
    x: float        # forward of the CoM [m]
    z: float        # above the CoM [m]
    pitch: float    # nose-down positive [rad]

    @classmethod
    def from_vehicle(cls, params, mount='camera_mount'):
        x, _, z, _, pitch, _ = (float(v) for v in params['mounts'][mount])
        return cls(x, z, pitch)


@dataclass
class InspectionConfig:
    standoff: float = 2.5          # camera -> pipe top along the optical axis [m]
    lateral_offset: float = 0.0    # left of the pipe direction [m]
    lead_in_out: bool = True


def standoff_geometry(camera, standoff):
    """(altitude of the CoM above the pipe top, horizontal look-ahead) [m]."""
    if not 0.05 < camera.pitch < math.pi / 2 - 0.05:
        raise ValueError('camera pitch must point forward and down (0 < pitch < 90 deg)')
    if standoff <= 0.0:
        raise ValueError('standoff must be positive')
    altitude = standoff * math.sin(camera.pitch) - camera.z
    if altitude <= 0.0:
        raise ValueError('standoff too small: the vehicle would be below the pipe top')
    return altitude, camera.x + standoff * math.cos(camera.pitch)


def _horizontal_normals(points):
    """Left normal (-ty, tx, 0) of every segment; vertical segments copy a neighbour."""
    d = np.diff(points, axis=0)
    h = np.hypot(d[:, 0], d[:, 1])
    normals = np.full((len(d), 3), np.nan)
    ok = h > 1e-9
    normals[ok] = np.column_stack((-d[ok, 1] / h[ok], d[ok, 0] / h[ok], np.zeros(ok.sum())))
    if not ok.any():
        raise ValueError('route has no horizontal extent')
    for i in range(len(d)):           # forward then backward fill
        if not ok[i] and i > 0 and np.all(np.isfinite(normals[i - 1])):
            normals[i] = normals[i - 1]
    for i in range(len(d) - 2, -1, -1):
        if not np.all(np.isfinite(normals[i])):
            normals[i] = normals[i + 1]
    return normals


def _vertex_offsets(normals):
    n = [normals[0]]
    for a, b in zip(normals[:-1], normals[1:]):
        m = a + b
        norm = np.linalg.norm(m)
        if norm < 1e-6:               # 180 deg reversal: no bisector
            n.append(a)
            continue
        m /= norm
        n.append(m / max(float(m @ a), 0.5))   # miter, length limited to 2
    n.append(normals[-1])
    return np.array(n)


def _trim_end(points, length, min_segment):
    """Shorten the polyline by `length` of horizontal arc length."""
    pts = [p.copy() for p in points]
    remaining = length
    while len(pts) >= 2:
        a, b = pts[-2], pts[-1]
        h = math.hypot(b[0] - a[0], b[1] - a[1])
        if h > remaining:
            pts[-1] = b + (a - b) * (remaining / h)
            if np.linalg.norm(pts[-1] - a) < min_segment and len(pts) > 2:
                pts.pop()
            break
        remaining -= h
        pts.pop()
    if len(pts) < 2:
        raise ValueError('route is shorter than the camera look-ahead')
    return np.array(pts)


def inspection_path(route, camera, config=InspectionConfig(), min_segment=0.2):
    """Returns (path (M, 3) world points, info dict)."""
    altitude, lookahead = standoff_geometry(camera, config.standoff)
    c = np.asarray(route.centerline, dtype=float)
    up = route.pipe_diameter / 2.0 + altitude
    path = c + np.array([0.0, 0.0, up])
    if config.lateral_offset != 0.0:
        path += config.lateral_offset * _vertex_offsets(_horizontal_normals(c))
    if config.lead_in_out:
        d0 = path[1] - path[0]
        h0 = math.hypot(d0[0], d0[1])
        if h0 > 1e-9:
            path[0] = path[0] - lookahead * np.array([d0[0] / h0, d0[1] / h0, 0.0])
        path = _trim_end(path, lookahead, min_segment)
    info = {'altitude': altitude, 'lookahead': lookahead, 'height_above_axis': up}
    return path, info


def validate_path(path, surface_z=0.0, min_depth=0.5, max_depth=9.0, geofence=18.0):
    """Reject paths the controller could not follow (depth envelope, geofence)."""
    path = np.asarray(path, dtype=float)
    depth = surface_z - path[:, 2]
    bad = np.nonzero((depth < min_depth) | (depth > max_depth))[0]
    if bad.size:
        raise ValueError(f'path point {bad[0]} has depth {depth[bad[0]]:.2f} m, outside the '
                         f'controller envelope [{min_depth}, {max_depth}] m')
    outside = np.nonzero(np.max(np.abs(path[:, :2]), axis=1) > geofence)[0]
    if outside.size:
        raise ValueError(f'path point {outside[0]} is outside the geofence '
                         f'|x|, |y| <= {geofence} m')
    return path
