# Configuration

Locations of the mission and IMU-spec YAML files packaged with ins_sim.

::: ins_sim.config

## Checking the files

Reading a mission or IMU-spec file and checking it against the rules of
the [mission](../mission-yaml.md) and [IMU spec](../imu-yaml.md)
references. `build_trajectory` and `load_imu_spec` read their files
through these functions.

::: ins_sim.config.checks
    options:
      members: [ConfigError, read_mission, read_mission_text, read_imu_spec, PHASE_KEYS]

## The mission model

A mission as Python objects, with the same field names and units as the
keys of the [mission reference](../mission-yaml.md). `mission_from_dict`
builds one from what `read_mission` returns, and `dump_mission` writes one
as format 2 YAML. `validate` checks one against the rules of the mission
reference, and `build` flies it, both from the YAML `dump_mission` writes.

::: ins_sim.config.mission
    options:
      members: [mission_from_dict, dump_mission, validate, build, Mission, Defaults, Site, RunwayRef, OnGround, Airborne, GroundRoll, Takeoff, Climb, Waypoint, Orbit, Racetrack, FigureEight, Raster, PatternExit, SpeedRamp, Landing, Approach, Touchdown, LandingAssessment]

## The runway table

Looking up a runway end in the runway table that ships with ins_sim:
about 36,000 open runway ends from [OurAirports](https://ourairports.com/data/),
which publishes its data in the public domain. The data are
community-collected and may be wrong or out of date, so use them for
simulation only, never for navigation.

::: ins_sim.config.runways
    options:
      members: [find_runway, RunwayEnd, RunwayNotFoundError]
