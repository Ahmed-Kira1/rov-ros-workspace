"""Thrust allocation derived from thruster positions and orientations (no ROS).

Each thruster i pushes with scalar thrust t_i [N] along its unit axis d_i,
applied at position r_i relative to the vehicle centre of mass (body frame).
The body wrench it produces is the column [d_i; r_i x d_i], so for all
thrusters

    w = B t,    w = [Fx, Fy, Fz, Mx, My, Mz] (body frame, about the CoM).

allocate() returns the minimum-norm thrusts t = pinv(B) w. Only the part of w
inside the column space of B can be produced; the rest is returned as
`unachievable` so callers can warn or reject. If any thrust exceeds its limit,
all thrusts are scaled by the same factor, which preserves the direction of
the achieved wrench.
"""

from dataclasses import dataclass

import numpy as np

AXES = ('force.x', 'force.y', 'force.z', 'torque.x', 'torque.y', 'torque.z')


@dataclass
class Thruster:
    name: str
    position: np.ndarray
    axis: np.ndarray
    min_thrust: float
    max_thrust: float


@dataclass
class AllocationResult:
    thrusts: np.ndarray        # [N], one per thruster, after saturation scaling
    achieved: np.ndarray       # wrench produced by `thrusts`
    unachievable: np.ndarray   # part of the request the thruster layout cannot produce
    scale: float               # 1.0 if no thruster saturated, otherwise < 1.0

    @property
    def saturated(self):
        return self.scale < 1.0


def thrusters_from_params(params):
    """Build Thruster objects from the `thrusters` list of simple_rov.yaml."""
    thrusters = []
    for entry in params['thrusters']:
        axis = np.asarray(entry['axis'], dtype=float)
        norm = np.linalg.norm(axis)
        if norm < 1e-9:
            raise ValueError(f"thruster '{entry['name']}' has a zero-length axis")
        lo, hi = float(entry['min_thrust']), float(entry['max_thrust'])
        if not lo < 0.0 < hi:
            raise ValueError(
                f"thruster '{entry['name']}': min_thrust < 0 < max_thrust is required "
                '(the allocator assumes bidirectional thrusters)')
        thrusters.append(Thruster(
            name=str(entry['name']),
            position=np.asarray(entry['position'], dtype=float),
            axis=axis / norm,
            min_thrust=lo,
            max_thrust=hi,
        ))
    if not thrusters:
        raise ValueError('no thrusters defined')
    return thrusters


def allocation_matrix(thrusters):
    """6 x N matrix mapping thrusts to the body wrench about the CoM."""
    cols = [np.concatenate([t.axis, np.cross(t.position, t.axis)]) for t in thrusters]
    return np.column_stack(cols)


class ThrustAllocator:

    def __init__(self, thrusters, axis_tolerance=1e-6):
        self.thrusters = thrusters
        self.B = allocation_matrix(thrusters)
        self.B_pinv = np.linalg.pinv(self.B)
        # Orthogonal projector onto the achievable wrench subspace.
        self.P = self.B @ self.B_pinv
        self.rank = int(np.linalg.matrix_rank(self.B))
        self._tol = axis_tolerance

    def axis_capability(self):
        """Classify each wrench axis as 'full', 'none' or 'coupled'.

        'full': the axis can be commanded on its own.
        'none': the layout produces no wrench on this axis at all.
        'coupled': only in combination with other axes.
        """
        caps = {}
        for k, name in enumerate(AXES):
            e = np.zeros(6)
            e[k] = 1.0
            if np.linalg.norm(e - self.P @ e) < self._tol:
                caps[name] = 'full'
            elif np.linalg.norm(self.P @ e) < self._tol:
                caps[name] = 'none'
            else:
                caps[name] = 'coupled'
        return caps

    def allocate(self, wrench):
        w = np.asarray(wrench, dtype=float).reshape(6)
        if not np.all(np.isfinite(w)):
            raise ValueError('wrench contains NaN or infinite values')

        thrusts = self.B_pinv @ w
        unachievable = w - self.B @ thrusts

        ratios = [
            t / th.max_thrust if t > 0.0 else t / th.min_thrust
            for t, th in zip(thrusts, self.thrusters)
        ]
        worst = max(ratios)
        scale = 1.0 if worst <= 1.0 else 1.0 / worst
        thrusts = thrusts * scale

        return AllocationResult(
            thrusts=thrusts,
            achieved=self.B @ thrusts,
            unachievable=unachievable,
            scale=scale,
        )
