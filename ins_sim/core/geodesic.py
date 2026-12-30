"""The geodesic between two points of an ellipsoid, for whole arrays at once.

A geodesic is the shortest way over the surface. It is found on the
auxiliary sphere, where each point has its reduced latitude and the geodesic
is a great circle, as Vincenty (1975) does. His iteration doesn't converge
between points almost opposite each other. There the heading at the start is
found by bisection instead, on the longitude difference it leads to, which
always grows with it (Karney, 2013).

`ins_sim.trajectory.great_circle` solves the same problem for one leg at a
time, by flying it.
"""

import numpy as np

# Further apart than this on the sphere [rad], points are solved by bisection
_NEARLY_OPPOSITE = np.pi - 0.1


def _longitude_excess(sin_a, sigma, sin_s, cos_s, cos_2m, f):
    """How much further the longitude goes on the sphere than on the ellipsoid [rad]."""
    cos2_a = 1.0 - sin_a * sin_a
    C = f / 16.0 * cos2_a * (4.0 + f * (4.0 - 3.0 * cos2_a))
    return (1.0 - C) * f * sin_a * (
        sigma + C * sin_s * (cos_2m + C * cos_s * (2.0 * cos_2m * cos_2m - 1.0)))


def _length(sin_a, sigma, sin_s, cos_s, cos_2m, a, b):
    """The length of a geodesic that spans the arc sigma of the sphere."""
    root = np.sqrt(1.0 + (1.0 - sin_a * sin_a) * (a * a - b * b) / (b * b))
    k1 = (root - 1.0) / (root + 1.0)
    A = (1.0 + 0.25 * k1 * k1) / (1.0 - k1)
    B = k1 * (1.0 - 0.375 * k1 * k1)
    d_sigma = B * sin_s * (cos_2m + 0.25 * B * (
        cos_s * (2.0 * cos_2m * cos_2m - 1.0)
        - B / 6.0 * cos_2m * (4.0 * sin_s * sin_s - 3.0) * (4.0 * cos_2m * cos_2m - 3.0)))
    return b * A * (sigma - d_sigma)


def _iterated(U1, U2, d_lambda, f):
    """Vincenty's iteration, for points not almost opposite each other.

    Returns:
        tuple: (north, east, arc): the direction at the start, not of unit
            length, and the arc as (sin_a, sigma, sin_s, cos_s, cos_2m).
    """
    sin_1, cos_1, sin_2, cos_2 = np.sin(U1), np.cos(U1), np.sin(U2), np.cos(U2)
    sin_d = np.sin(U2 - U1)
    omega = d_lambda                                    # the longitude difference on the sphere
    for _ in range(50):
        east = cos_2 * np.sin(omega)
        # cos U1 sin U2 - sin U1 cos U2 cos(omega), without its loss of digits
        north = sin_d + 2.0 * sin_1 * cos_2 * np.sin(0.5 * omega) ** 2
        sin_s = np.hypot(east, north)
        cos_s = sin_1 * sin_2 + cos_1 * cos_2 * np.cos(omega)
        sigma = np.arctan2(sin_s, cos_s)
        sin_a = cos_1 * east / np.where(sin_s > 0.0, sin_s, 1.0)
        cos2_a = 1.0 - sin_a * sin_a
        # Along the equator the last term is 0 / 0, and doesn't matter
        cos_2m = cos_s - np.where(cos2_a > 1e-15, 2.0 * sin_1 * sin_2
                                  / np.where(cos2_a > 1e-15, cos2_a, 1.0), 0.0)
        before = omega
        omega = d_lambda + _longitude_excess(sin_a, sigma, sin_s, cos_s, cos_2m, f)
        if np.abs(omega - before).max(initial=0.0) < 1e-14:
            break
    return north, east, (sin_a, sigma, sin_s, cos_s, cos_2m)


def _bisected(U1, U2, d_lambda, f):
    """`_iterated` for any two points, by bisection on the heading at the start."""
    # Solved with the start in the south, and at least as far from the equator
    # as the end, travelling east. The answer is reflected back afterwards.
    swap = np.abs(U1) < np.abs(U2)
    U1, U2 = np.where(swap, U2, U1), np.where(swap, U1, U2)
    flip = U1 > 0.0
    # Just off the equator, since on it the heading doesn't say which way is taken
    U1, U2 = np.minimum(np.where(flip, -U1, U1), -1e-15), np.where(flip, -U2, U2)
    sin_1, cos_1, sin_2, cos_2 = np.sin(U1), np.cos(U1), np.sin(U2), np.cos(U2)
    target = np.abs(d_lambda)
    more = np.maximum((sin_1 - sin_2) * (sin_1 + sin_2), 0.0)   # cos^2 U2 - cos^2 U1

    def arc(x):
        """The geodesic that starts x south of East, up to where it reaches U2 northbound."""
        north, east = -np.sin(x), np.cos(x)
        sin_a = east * cos_1
        north_2 = np.sqrt((north * cos_1) ** 2 + more)          # both times cos U
        s_1, s_2 = np.arctan2(sin_1, north * cos_1), np.arctan2(sin_2, north_2)
        w_1 = np.arctan2(sin_a * sin_1, north * cos_1)
        w_2 = np.arctan2(sin_a * sin_2, north_2)
        sigma = np.maximum(s_2 - s_1, 0.0)
        sin_s, cos_s, cos_2m = np.sin(sigma), np.cos(sigma), np.cos(s_1 + s_2)
        excess = _longitude_excess(sin_a, sigma, sin_s, cos_s, cos_2m, f)
        return w_2 - w_1 - excess, (sin_a, sigma, sin_s, cos_s, cos_2m), north, east, north_2

    low, high = np.full_like(U1, -0.5 * np.pi), np.full_like(U1, 0.5 * np.pi)
    for _ in range(110):                    # close to the equator, x can be as small as U1
        x = 0.5 * (low + high)
        short = arc(x)[0] < target
        low, high = np.where(short, x, low), np.where(short, high, x)
    _, found, north, east, north_2 = arc(high)
    # Both parts times cos U there. A geodesic flown back the other way, and
    # mirrored to go east again, starts with the opposite northward part.
    north = np.where(swap, -north_2, north * cos_1)
    return (np.where(flip, -north, north), np.where(d_lambda < 0.0, -found[0], found[0]), found)


def geodesic_offset(L_b0, L_b, d_lambda, a, b):
    """The length of the geodesic from one point to another, split along its start's axes.

    Args:
        L_b0: Geodetic latitude of the start [rad].
        L_b: Geodetic latitude of the end [rad].
        d_lambda: Longitude of the end less that of the start [rad].
        a: Semi-major axis of the ellipsoid [m].
        b: Semi-minor axis of the ellipsoid [m].

    All are broadcast against each other.

    Returns:
        tuple[numpy.ndarray, numpy.ndarray]: The geodesic's length times the
            cosine and the sine of its heading at the start [m]. Where two
            ways are equally short, as between opposite poles, one of them.
    """
    L_b0, L_b, d_lambda, a, b = np.broadcast_arrays(L_b0, L_b, d_lambda, a, b)
    shape = L_b.shape
    L_b0, L_b, d_lambda, a, b = (np.ravel(x) for x in (L_b0, L_b, d_lambda, a, b))
    d_lambda = d_lambda - 2.0 * np.pi * np.round(d_lambda / (2.0 * np.pi))
    U1, U2 = (np.arctan2(b * np.sin(L), a * np.cos(L)) for L in (L_b0, L_b))
    cos_angle = np.sin(U1) * np.sin(U2) + np.cos(U1) * np.cos(U2) * np.cos(d_lambda)
    opposite = cos_angle < np.cos(_NEARLY_OPPOSITE)
    result = np.empty((2, L_b.size))
    for solve, at in ((_iterated, ~opposite), (_bisected, opposite)):
        if at.any():
            a_, b_ = a[at], b[at]
            north, east, arc = solve(U1[at], U2[at], d_lambda[at], (a_ - b_) / a_)
            size = np.hypot(north, east)
            scale = _length(*arc, a_, b_) / np.where(size > 0.0, size, 1.0)
            result[:, at] = north * scale, east * scale
    return result[0].reshape(shape), result[1].reshape(shape)
