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
      members: [mission_from_dict, dump_mission, validate, build, Mission, Defaults, Site, OnGround, Airborne, GroundRoll, Takeoff, Climb, Waypoint, Loiter, SpeedRamp]
