"""The wander-azimuth frame: its rotations and rates, at the poles as well."""

import numpy as np
import pytest

from ins_sim.core.earth_model import WGS84_OMEGA, earth_rate_n, normal_gravity, transport_rate_n
from ins_sim.core.wander import (
    _advance_wander_scalar, _earth_rate_w_scalar, _gravity_w_scalar, _transport_rate_w_scalar,
    advance_wander_matrix, earth_rate_w, transport_rate_w, wander_matrix, wander_position,
)

POLES = [np.pi / 2, -np.pi / 2]


def _random(n=2000, max_lat_deg=89.0):
    """Random positions, wander angles, velocities and heights."""
    rng = np.random.default_rng(1)
    lat = np.radians(rng.uniform(-max_lat_deg, max_lat_deg, n))
    lon, psi = rng.uniform(-np.pi, np.pi, (2, n))
    return lat, lon, psi, rng.uniform(-300.0, 300.0, (n, 3)), rng.uniform(-100.0, 20e3, n)


def _n_to_w(psi):
    """C_n^w for each wander angle."""
    zero, one = np.zeros_like(psi), np.ones_like(psi)
    return np.array([[np.cos(psi), np.sin(psi), zero], [-np.sin(psi), np.cos(psi), zero],
                     [zero, zero, one]]).transpose(2, 0, 1)


def _angle(a, b):
    """Difference of two angles, the short way round."""
    return (a - b + np.pi) % (2.0 * np.pi) - np.pi


def test_the_axes_are_north_east_and_down_turned_by_the_wander_angle():
    lat, lon, psi, _, _ = _random()
    zero = np.zeros_like(lat)
    down = -np.array([np.cos(lat) * np.cos(lon), np.cos(lat) * np.sin(lon), np.sin(lat)]).T
    east = np.array([-np.sin(lon), np.cos(lon), zero]).T
    C_e_n = np.stack([np.cross(east, down), east, down], axis=1)
    C_e_w = wander_matrix(lat, lon, psi)
    np.testing.assert_allclose(C_e_w, _n_to_w(psi) @ C_e_n, atol=1e-15)
    np.testing.assert_allclose(C_e_w @ C_e_w.transpose(0, 2, 1), np.eye(3)[None].repeat(len(lat), 0),
                               atol=1e-15)


def test_the_rates_are_the_ned_rates_turned_through_the_wander_angle():
    lat, lon, psi, v_n, h = _random()
    C_n_w, C_e_w = _n_to_w(psi), wander_matrix(lat, lon, psi)
    v_w = np.einsum("mij,mj->mi", C_n_w, v_n)
    np.testing.assert_allclose(earth_rate_w(C_e_w), np.einsum("mij,mj->mi", C_n_w, earth_rate_n(lat)),
                               atol=1e-15 * WGS84_OMEGA * 10)
    omega_en_n = transport_rate_n(v_n, lat, h)
    omega_en_n[:, 2] = 0.0                      # w doesn't turn about Down
    np.testing.assert_allclose(transport_rate_w(v_w, C_e_w, h),
                               np.einsum("mij,mj->mi", C_n_w, omega_en_n), rtol=0, atol=1e-19)


def test_the_position_and_wander_angle_survive_the_round_trip():
    lat, lon, psi, _, _ = _random()
    back = wander_position(wander_matrix(lat, lon, psi))
    np.testing.assert_allclose(back.L_b, lat, atol=1e-14)
    np.testing.assert_allclose(_angle(back.lambda_b, lon), 0.0, atol=1e-13)
    np.testing.assert_allclose(_angle(back.psi_nw, psi), 0.0, atol=1e-13)


@pytest.mark.parametrize("pole", POLES)
@pytest.mark.parametrize("distance_m", [1000.0, 1.0, 1e-3])
def test_the_latitude_keeps_its_precision_near_a_pole(pole, distance_m):
    # cos L_b, not L_b, holds the distance: the latitude itself is a float
    # near pi/2, which resolves 1.4 nm on the ground.
    lat = pole - np.sign(pole) * distance_m / 6.4e6
    lon, psi = np.random.default_rng(2).uniform(-np.pi, np.pi, (2, 500))
    back = wander_position(wander_matrix(lat, lon, psi))
    assert np.abs(back.L_b - lat).max() * 6.4e6 < 3e-9                      # metres
    # The longitude is as good as the distance to the pole allows
    assert np.abs(_angle(back.lambda_b, lon)).max() * distance_m < 3e-9


@pytest.mark.parametrize("pole", POLES)
@pytest.mark.parametrize("distance_m", [0.0, 1e-9, 1e-7, 1.0])
def test_a_matrix_near_a_pole_is_given_back_with_its_rounding_errors(pole, distance_m):
    # After an update every term carries rounding errors, which near a pole
    # are all that is left of the longitude. The two angles must still agree.
    rng = np.random.default_rng(3)
    lon, psi = rng.uniform(-np.pi, np.pi, (2, 500))
    C_e_w = wander_matrix(pole - np.sign(pole) * distance_m / 6.4e6, lon, psi)
    C_e_w = C_e_w + rng.normal(0.0, 1e-16, C_e_w.shape)
    np.testing.assert_allclose(wander_matrix(*wander_position(C_e_w)), C_e_w, atol=3e-15)


@pytest.mark.parametrize("pole", POLES)
def test_at_a_pole_the_longitude_is_zero_and_the_wander_angle_holds_the_rest(pole):
    lat, lon, psi = wander_position(wander_matrix(pole, 0.4, 0.3))
    assert (lat, lon) == (pole, 0.0)
    assert psi == pytest.approx(0.3 - np.sign(pole) * 0.4, abs=1e-15)


@pytest.mark.parametrize("pole", POLES)
def test_the_rates_are_finite_and_continuous_across_a_pole(pole):
    # A straight pass over the pole in 10 cm steps, at 250 kt
    speed, step = 128.6, 0.1
    C = advance_wander_matrix(wander_matrix(pole, 0.7, -0.2), [0.0, 5.0 / 6.4e6, 0.0])
    rates, latitudes = [], []
    for _ in range(101):
        omega = transport_rate_w([speed, 0.0, 0.0], C, 3000.0)
        rates.append(np.concatenate([omega, earth_rate_w(C)]))
        latitudes.append(wander_position(C).L_b)
        C = advance_wander_matrix(C, omega * step / speed)
    rates = np.degrees(rates) * 3600.0
    assert np.all(np.isfinite(rates)) and np.all(np.isfinite(latitudes))
    assert np.abs(np.diff(rates, axis=0)).max() < 1e-6                      # deg/h
    assert np.linalg.norm(rates[50, :3]) == pytest.approx(4.14, abs=0.01)
    from_pole = (np.pi / 2 - np.abs(latitudes)) * 6.4e6
    assert from_pole.min() < 0.1 and from_pole[0] > 4.9 and from_pole[-1] > 4.9


def test_advancing_follows_the_position_rates_of_ned():
    # One small step against the NED position equations, at mid latitude
    lat, lon, psi, v_n, h, dt = 0.7, -1.2, 0.5, np.array([90.0, -140.0, 0.0]), 5000.0, 1e-3
    C_e_w = wander_matrix(lat, lon, psi)
    v_w = _n_to_w(np.array([psi]))[0] @ v_n
    after = wander_position(advance_wander_matrix(C_e_w, transport_rate_w(v_w, C_e_w, h) * dt))
    omega_en_n = transport_rate_n(v_n, lat, h)
    lon_rate = omega_en_n[0] / np.cos(lat)
    assert (after.L_b - lat) / dt == pytest.approx(-omega_en_n[1], rel=1e-6)
    assert (after.lambda_b - lon) / dt == pytest.approx(lon_rate, rel=1e-6)
    # NED turns about Down and w doesn't, so the wander angle takes it up
    assert (after.psi_nw - psi) / dt == pytest.approx(-omega_en_n[2], rel=1e-6)


def test_advancing_keeps_the_matrix_orthonormal():
    C = wander_matrix(0.3, 0.2, 0.1)
    theta = np.array([3e-6, -5e-6, 0.0])
    for _ in range(20_000):
        C = advance_wander_matrix(C, theta)
    np.testing.assert_allclose(C @ C.T, np.eye(3), atol=1e-15)
    # The steps share an axis, so together they are one large turn
    once = advance_wander_matrix(wander_matrix(0.3, 0.2, 0.1), 20_000 * theta)
    np.testing.assert_allclose(C, once, atol=1e-12)


def test_the_scalar_versions_agree():
    lat, lon, psi, v, h = _random(200, max_lat_deg=90.0)
    theta = np.random.default_rng(4).normal(0.0, 1e-4, (200, 3)) * [1.0, 1.0, 0.0]
    theta[0] = 0.0
    C_e_w = wander_matrix(lat, lon, psi)
    earth, transport = earth_rate_w(C_e_w), transport_rate_w(v, C_e_w, h)
    advanced = advance_wander_matrix(C_e_w, theta)
    for i, C in enumerate(C_e_w.reshape(-1, 9).tolist()):
        assert _earth_rate_w_scalar(C) == pytest.approx(earth[i], rel=1e-14, abs=0.0)
        assert _transport_rate_w_scalar(*v[i, :2].tolist(), C, float(h[i])) == pytest.approx(
            transport[i], rel=1e-13, abs=1e-20)
        assert _gravity_w_scalar(C[8], float(h[i])) == pytest.approx(
            normal_gravity(lat[i], h[i]), rel=1e-15)
        np.testing.assert_allclose(_advance_wander_scalar(C, *theta[i, :2].tolist()),
                                   advanced[i].ravel(), atol=5e-16)


def test_one_position_and_many_have_matching_shapes():
    one, many = wander_matrix(0.1, 0.2, 0.3), wander_matrix(np.full(4, 0.1), 0.2, 0.3)
    assert one.shape == (3, 3) and many.shape == (4, 3, 3)
    assert np.ndim(wander_position(one).lambda_b) == 0
    assert wander_position(many).lambda_b.shape == (4,)
    assert transport_rate_w([1.0, 2.0, 0.0], one, 0.0).shape == (3,)
    assert transport_rate_w([1.0, 2.0, 0.0], many, 0.0).shape == (4, 3)
    assert advance_wander_matrix(one, [0.0, 0.0, 0.0]).shape == (3, 3)


@pytest.mark.parametrize("pole", POLES)
def test_the_longitude_at_a_pole_can_be_chosen(pole):
    C_e_w = wander_matrix(pole, 0.7, 0.2)
    for lambda_pole in (0.0, 0.7, -2.0):
        position = wander_position(C_e_w, lambda_pole)
        assert position.lambda_b == lambda_pole
        np.testing.assert_allclose(wander_matrix(*position), C_e_w, atol=1e-15)
    assert wander_position(C_e_w, 0.7).psi_nw == pytest.approx(0.2)
