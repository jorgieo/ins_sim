# Earth model

The WGS-84 ellipsoid: radii of curvature, Earth rotation rate, transport
rate and gravity. Every function accepts a scalar or an array of samples.

::: ins_sim.core.earth_model

## Wander-azimuth frame

The rotations and rates of a level frame that also works at the poles. The
navigator doesn't use them yet.

::: ins_sim.core.wander
    options:
      heading_level: 3
