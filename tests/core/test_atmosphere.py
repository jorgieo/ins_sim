import math

import pytest

from ins_sim.core.atmosphere import ISA_TOP, mach_to_speed

KT = 0.514444


@pytest.mark.parametrize("h, a", [
    # Speeds of sound tabulated in the 1976 standard atmosphere, by geopotential altitude.
    (0.0, 340.294), (5000.0, 320.529), (10000.0, 299.463),
    (11000.0, 295.070), (15000.0, 295.070), (20000.0, 295.070),
])
def test_mach_1_is_the_tabulated_speed_of_sound(h, a):
    assert mach_to_speed(1.0, h) == pytest.approx(a, abs=2e-3)


@pytest.mark.parametrize("alt_ft", [36_089.24, 41_000.0, 45_000.0, 60_000.0])
def test_mach_0_8_is_one_speed_above_the_tropopause(alt_ft):
    assert mach_to_speed(0.8, alt_ft * 0.3048) / KT == pytest.approx(458.9, abs=0.05)


def test_below_the_tropopause_the_formula_is_unchanged():
    # To the last bit, so results at lower altitudes stay the same.
    h = 15_000.0 * 0.3048
    assert mach_to_speed(0.8, h) == 0.8 * 340.294 * math.sqrt((288.15 - 0.0065 * h) / 288.15)


@pytest.mark.parametrize("h", [math.nextafter(ISA_TOP, math.inf), 50_000.0])
def test_above_the_modelled_layers_is_an_error(h):
    with pytest.raises(ValueError, match="can't be converted above 20000 m"):
        mach_to_speed(0.8, h)
