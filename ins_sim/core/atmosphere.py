"""Speeds from Mach numbers in the International Standard Atmosphere (ISA).

Only the two lowest layers are modelled: the troposphere, where the air
cools with altitude, and the layer above it up to 20 km, where the
temperature is constant. Altitudes are taken as the geopotential altitudes
of the standard. The constants are listed under
[Atmosphere][atmosphere] in the units reference.
"""

import math

ISA_T0 = 288.15
"""Sea-level temperature of the standard atmosphere [K]."""

ISA_A0 = 340.294
"""Sea-level speed of sound of the standard atmosphere [m/s]."""

ISA_LAPSE = 0.0065
"""Fall of the temperature with altitude below the tropopause [K/m]."""

ISA_TROPOPAUSE = 11000.0
"""Altitude above which the temperature stays constant [m]."""

ISA_TOP = 20000.0
"""Highest altitude modelled [m]; the temperature rises again above it."""


def mach_to_speed(mach: float, h: float) -> float:
    """Returns the true airspeed of a Mach number in the standard atmosphere.

    Args:
        mach: Mach number [dimensionless].
        h: Altitude above mean sea level [m], at most `ISA_TOP`.

    Returns:
        float: Speed [m/s].

    Raises:
        ValueError: h is above `ISA_TOP`.

    Examples:
        Mach 0.8 is the same speed at 11 km and at 15 km:

        >>> from ins_sim.core.atmosphere import mach_to_speed
        >>> [round(mach_to_speed(0.8, h), 1) for h in (0.0, 11000.0, 15000.0)]
        [272.2, 236.1, 236.1]
    """
    if h > ISA_TOP:
        raise ValueError(f"a Mach number can't be converted above {ISA_TOP:g} m, "
                         f"and the altitude is {h:g} m")
    temperature = ISA_T0 - ISA_LAPSE * min(h, ISA_TROPOPAUSE)
    return mach * ISA_A0 * math.sqrt(temperature / ISA_T0)
