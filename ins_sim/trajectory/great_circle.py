"""Great-circle legs: the shortest way between two points on the WGS-84 ellipsoid.

A path that keeps a constant direction in the wander-azimuth frame of
`ins_sim.core.wander` never turns about the vertical, which makes it a
geodesic: the ellipsoid's version of a great circle. So one is followed here
by carrying that frame along it, and the leg between two points is found by
aiming at the second until the path ends on it. Nothing divides by cos L_b,
so a path can start at a pole or cross one.

The paths are followed at a constant height. Their lengths are at that
height too, as the truth flies them, not on the ellipsoid.
"""

from math import atan2, ceil, cos, degrees, hypot, radians, sin, sqrt

import numpy as np
import numpy.typing as npt

from ins_sim.core.wander import _transport_rate, wander_matrix, wander_position

#: Two points further apart than this are almost opposite each other on the
#: Earth, where the shortest path isn't unique, or can jump to another side.
MAX_ANGLE_DEG = 179.0

_R = 6.371e6            # a mean Earth radius [m]: sets the steps, not the results
_STEP = 0.01            # the longest integration step, as an angle at the Earth's centre [rad]


def _carried(C, ds, h_b, sqrt_):
    """C_e^w carried a distance ds along its x axis, by one fourth-order Runge-Kutta step.

    C is the nine terms of the matrix, row by row, as floats, or as arrays
    to take many steps at once.
    """
    def slope(C):
        w_x, w_y, _ = _transport_rate(1.0, 0.0, C[2], C[5], C[8], h_b, sqrt_)
        # -[omega_ew^w x] C_e^w, with no part about Down
        return ([-w_y * d for d in C[6:]] + [w_x * d for d in C[6:]]
                + [w_y * x - w_x * y for x, y in zip(C[:3], C[3:6])])

    def moved(k, by):
        return [c + by * q for c, q in zip(C, k)]

    k1 = slope(C)
    k2 = slope(moved(k1, 0.5 * ds))
    k3 = slope(moved(k2, 0.5 * ds))
    k4 = slope(moved(k3, ds))
    return [c + ds / 6.0 * (a + 2.0 * (b + d) + e)
            for c, a, b, d, e in zip(C, k1, k2, k3, k4)]


def _start(lat_deg, lon_deg, heading):
    """C_e^w at a point, with its x axis along the heading [rad], as nine floats."""
    return wander_matrix(radians(lat_deg), radians(lon_deg), heading).ravel().tolist()


def _turned(C, angle):
    """C_e^w, shape (3, 3), with its x axis turned clockwise by an angle [rad], as nine floats."""
    x, y, z = np.asarray(C)
    return [*(cos(angle) * x + sin(angle) * y).tolist(),
            *(cos(angle) * y - sin(angle) * x).tolist(), *z.tolist()]


def _shortest_path(C_start, up, h_b):
    """The shortest path from the origin of a wander frame to another point.

    Args:
        C_start: C_e^w at the start, shape (3, 3).
        up: Unit vector along the end's vertical, in ECEF, shape (3,).
        h_b: Geodetic height the path is flown at [m].

    Returns:
        tuple: (heading, distance_m, C_end): the path's direction, from the
            frame's x axis [rad], its length [m], and C_e^w at the end, of
            the same frame carried along the path, shape (3, 3).

    Raises:
        ValueError: If the points are more than `MAX_ANGLE_DEG` apart.
    """
    # --8<-- [start:great_circle]
    # On a sphere: where the end's vertical points, seen from the start
    ahead, right, below = C_start @ up
    heading, angle = atan2(right, ahead), atan2(hypot(ahead, right), -below)
    if angle > radians(MAX_ANGLE_DEG):
        raise ValueError("the two points are almost opposite each other on the Earth, "
                         "where the shortest path isn't unique")
    if angle < 1e-12:                                   # the same point
        return 0.0, 0.0, C_start
    distance = angle * (_R + h_b)
    steps = ceil(angle / _STEP)
    for _ in range(100):
        # Follow the path, then correct it by how far the end lies ahead and right
        C = _turned(C_start, heading)
        for _ in range(steps):
            C = _carried(C, distance / steps, h_b, sqrt)
        x, y, z = (np.reshape(C, (3, 3)) @ up).tolist()
        # Turned back by the heading just flown: over a short way, the
        # correction below can still be a large angle
        C_end = np.reshape(_turned(np.reshape(C, (3, 3)), -heading), (3, 3))
        distance += atan2(x, -z) * (_R + h_b)
        heading += y / sin(angle)
        if hypot(x, y) < 1e-12:                         # within 10 micrometres
            return heading, distance, C_end
    # --8<-- [end:great_circle]
    raise ValueError("the shortest path between the two points wasn't found")


def great_circle(lat1_deg: float, lon1_deg: float, lat2_deg: float, lon2_deg: float,
                 h_b: float = 0.0) -> tuple[float, float]:
    """Finds the shortest path from one point to another.

    Args:
        lat1_deg: Latitude of the start [deg].
        lon1_deg: Longitude of the start [deg].
        lat2_deg: Latitude of the end [deg].
        lon2_deg: Longitude of the end [deg].
        h_b: Geodetic height the path is flown at [m]. Defaults to 0.0.

    Returns:
        tuple[float, float]: (heading_deg, distance_m), the true heading at
            the start, in [0, 360), and the length at height `h_b`. At a
            pole, North is along the start's meridian.

    Raises:
        ValueError: If the points are more than `MAX_ANGLE_DEG` apart.

    Examples:
        New York (JFK) to London (LHR):

        >>> from ins_sim.trajectory.great_circle import great_circle
        >>> heading_deg, distance_m = great_circle(40.6, -73.8, 51.6, -0.5)
        >>> round(heading_deg, 6), round(distance_m, 2)
        (51.198883, 5551759.4)
    """
    up = -wander_matrix(radians(lat2_deg), radians(lon2_deg), 0.0)[2]     # at the end
    heading, distance, _ = _shortest_path(
        wander_matrix(radians(lat1_deg), radians(lon1_deg), 0.0), up, h_b)
    return degrees(heading) % 360.0, distance


def follow_great_circle(lat_deg: float, lon_deg: float, heading_deg: float,
                        distance_m: npt.ArrayLike,
                        h_b: float = 0.0) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Finds the points of a great circle at given distances from its start.

    Args:
        lat_deg: Latitude of the start [deg].
        lon_deg: Longitude of the start [deg].
        heading_deg: True heading at the start [deg].
        distance_m: Distances along the path, each 0 or more, shape (N,) [m].
        h_b: Geodetic height the path is flown at [m]. Defaults to 0.0.

    Returns:
        tuple: (L_b, lambda_b, psi), the latitude, the longitude and the
            true heading of the path there, each of shape (N,) [rad]. The
            longitude and the heading are continuous, except across a pole.

    Raises:
        ValueError: If a distance is below 0.
    """
    distance_m = np.asarray(distance_m, dtype=float)
    if distance_m.min(initial=0.0) < 0.0:
        raise ValueError("`distance_m` must be 0 or more")
    step_m = _STEP * _R
    nodes = [_start(lat_deg, lon_deg, radians(heading_deg))]
    for _ in range(int(distance_m.max(initial=0.0) // step_m)):
        nodes.append(_carried(nodes[-1], step_m, h_b, sqrt))
    # Each point is one step, of its own length, from the node before it
    before = (distance_m // step_m).astype(int)
    C = _carried(list(np.array(nodes)[before].T), distance_m - before * step_m, h_b, np.sqrt)
    start = radians(lon_deg)
    L_b, lambda_b, psi = wander_position(np.stack(C, axis=-1).reshape(-1, 3, 3), start)
    lambda_b = np.unwrap(np.concatenate([[start], lambda_b]))[1:]
    psi = np.unwrap(np.concatenate([[radians(heading_deg)], psi]))[1:]
    return L_b, lambda_b, psi
