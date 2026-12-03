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
      members: [ConfigError, read_mission, read_imu_spec, PHASE_KEYS]
