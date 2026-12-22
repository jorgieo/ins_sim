# Writing a mission

A mission file describes a flight the way a pilot would plan it: where it
departs, then a list of phases (take-off, climbs, legs to waypoints,
holding patterns, speed changes) in feet, knots and degrees. The simulator
flies the plan smoothly, and the result becomes the truth that every
Monte Carlo trial tries to follow. This page builds an example mission and
explains how the simulator flies each part. The
[Mission YAML](../reference/mission-yaml.md) reference lists every key.

## Start from a copy

Mission files are plain text in the YAML format. Open the app's
`trajectories` folder (see [User guide](index.md#missions-and-imu-specs)),
copy `bqn_departure.yaml` or the example below to a new name, and edit it
in any text editor. It appears in the app's **Trajectory** list the next
time you open the list.

Three rules of YAML matter here: indent with spaces, never tabs; start
each list item, here each phase, with a dash; and anything after a `#` is
a comment.

## An example: a training flight

This half-hour flight from Rafael Hernández Airport (BQN) uses every kind
of phase:

```yaml
--8<-- "docs/examples/missions/training_flight.yaml"
```

The file has these parts:

- **`name`** is for your reference; the app lists missions by file name.
- **`format: 2`** says which version of the mission format the file
  follows. Files written before 0.6.0, without it, still load; the
  [reference](../reference/mission-yaml.md#format-1) explains the
  differences.
- **`start`** is the starting point: here `on_ground`, on the runway, with
  its elevation in feet above mean sea level and the runway heading that
  the ground roll and takeoff fly. To start on a real runway, give it by
  name instead, as `runway: {airport: TJBQ, runway: "08"}`, and ins_sim
  looks up its position, elevation and heading in its runway table. Quote
  a runway that starts with 0: YAML reads `07` unquoted as the number 7.
- **`defaults`** holds settings that several phases share, here the bank
  angle for the turns onto each leg.
- **`simulation_time`** holds a time step that only a Python script uses,
  and only when it gives no time step of its own. The app and the command
  line always use their own setting.
- **`phases`** lists the flight, in order. Each phase starts where the
  previous one ended, with its position, heading, speed and altitude.

## The phases

| Phase | What the aircraft does |
| ----- | ---------------------- |
| `ground_roll` | Accelerates from rest along the runway heading, reaching `speed_final_kt` after `run_length_m` metres. A mission that starts on the ground starts with one, and only one. |
| `takeoff` | Pitches up from level to `pitch_deg` over `duration_s` seconds, on the runway heading, while the speed changes to `speed_kt`. It comes straight after the `ground_roll`. |
| `climb` | Climbs straight ahead at `speed_kt`, at a flight-path angle of `pitch_deg`, to `to_altitude_ft`. If the target is lower, it descends at that angle instead. |
| `waypoint` | Turns toward the fix at `lat_deg`, `lon_deg`, then flies straight to it, climbing or descending steadily to `alt_ft` on the way. `speed_kt` sets the leg's speed; without it the aircraft keeps its current speed. An optional `pattern` then flies a shape entered at the fix, at `bank_angle_deg` (by default the mission's `defaults.bank_angle_deg`): an `orbit` of `turns` full circles, to the `right` (the default) or `left`, or a `racetrack` of `laps` laps whose inbound leg ends at the fix, on `inbound_course_deg` (by default the course flown in), with outbound legs of `leg_time_min` (1 by default) or `leg_length_nm`, and `turns` to the `right` or `left`, or a `figure_eight` of `loops` loops of two circles that touch at the fix, on `axis_deg` (by default the course flown in), turning first to the `first_turn` side, or a `raster` survey of `lines` parallel lines of `line_length_nm`, `line_spacing_m` apart, the first from the fix on `track_deg` (by default the course flown in), with the second to the `first_turn` side. A pattern's `exit` ends it at another `alt_ft` or `speed_kt`, changed over the whole pattern or on its last leg. |
| `speed_ramp` | Changes speed steadily, over `duration_s` seconds, to `speed_end_kt` or to the Mach number `speed_end_mach`, keeping heading and altitude. |
| `landing` | Lands on a `runway` from the table or at a `site`, straight in along a final of `approach.final_length_nm` on a glide path of `glide_path_deg`, touching down `touchdown.distance_m` past the threshold. Then it stops, which a `ground_roll` may follow; touches and goes, so a `takeoff` follows; or ends the mission. Flown so far down to crossing the threshold, where the mission ends: see the [reference](../reference/mission-yaml.md#landing). |

A Mach number is converted to a speed with the speed of sound of the
International Standard Atmosphere at the altitude of the last `climb` or
`waypoint`: Mach 0.8 at 15,000 ft is 501 kt.

## Check a mission before running it

The quickest check is in the app: run 2 trials at a 1 s time step and look
at the **3D Trajectory** and **Map** tabs. The log also reports the
mission's length and duration.

For more detail, this script flies a mission and reports its duration,
distance, limits, and how close the track passes each waypoint:

```python
--8<-- "docs/examples/mission_summary.py"
```

For the training flight it prints:

```text
--8<-- "docs/examples/mission_summary.txt"
```

The aircraft passes within a few metres of every waypoint, at its planned
altitude. The exception is the second waypoint, which ends a descent: it
is passed 12 ft high, because the smoothing described below rounds off
the end of the descent.

## How the simulator flies a plan

The simulator turns the plan into a smooth flight that obeys the laws of
motion, rather than one that passes exactly through every point:

- **Turns.** The aircraft turns onto each leg at
  `defaults.bank_angle_deg`, in a coordinated turn: the bank angle follows from
  the speed and the turn rate, and there is no sideslip.
- **Legs end on their waypoints.** After the turn onto a leg, the
  aircraft flies a constant heading from where the turn ended to the
  waypoint: a rhumb line on the WGS-84 ellipsoid. A rhumb line is not the
  shortest route; on long legs it bows away from the great circle, by
  about 11 km over 1,000 km.
- **Phases end exactly where they should.** A phase lasts a whole number
  of time steps, so a leg, climb or turn would rarely end exactly on its
  waypoint, altitude or heading. Instead, its speed or turn rate is
  adjusted very slightly, usually by well under 1%, so that it does.
- **Climbs and descents on a leg are steady.** A waypoint leg changes
  altitude at a constant angle, set by the leg's length. A short leg with a
  large altitude change therefore makes a steep climb or dive: a 3°
  descent needs about 19 km for every 1,000 m.
- **Speed changes belong in a `speed_ramp`.** A waypoint's `speed_kt`
  takes effect at the end of its turn, so a large change there is abrupt.
- **Transitions are smoothed.** The velocity is smoothed over about two
  seconds, so the bank and pitch change over a few seconds at every phase
  boundary, as in a real aircraft. A mission that starts in the air flies
  about 8 seconds level, at the start's heading and speed, before its first
  phase, so that it starts exactly as its `start` says.
- **Corners are rounded.** The smoothing makes the track cut each corner
  slightly, by a few metres where a turn starts. Where a climb or descent
  ends, the track levels off early, at about the vertical speed times
  0.8 s: 20 ft for a 3° descent at 280 kt.
- **What is not modelled.** There is no wind, no angle of attack (the
  pitch equals the flight-path angle) and no sideslip. Heights are
  measured from the WGS-84 ellipsoid, and the start's elevation is used
  as such, since ins_sim has no geoid model.

The [Truth trajectory & ideal IMU](../theory/truth-kinematics.md) page
explains how the flown plan becomes the truth and the perfect IMU outputs.

## When a mission fails to load

A mission that does not appear in the **Trajectory** list either has a
YAML syntax error (often a tab, or a missing colon or dash) or has no
`phases` section. **Browse…** says so when you pick it.

A mission that appears but has a mistake doesn't run. **Run Simulation**
checks the file first and shows the problem in a red bar above the
results, starting with the file name and, where it can, the line. A
script or `main.py` raises the same message as a `ConfigError`, a kind of
`ValueError`. The common ones:

| Message, after `mission.yaml, line N:` | Cause |
| ------- | ----- |
| ``phase 3 (climb) has no `speed_kt` `` | A phase lacks a required key, here `speed_kt`. When the phase has a key spelt nearly the same, such as `speed_kts`, the message asks whether that is a misspelling. The [reference](../reference/mission-yaml.md) lists each phase's keys. |
| ``phase 1 (ground_roll): `run_length_m` must be a number, not 'long'`` | Text, or `true`/`false`, where a number belongs. |
| `the first phase must be a 'ground_roll'...` | The first phase is something else, or the phases are out of order. |
| `phase 5 (ground_roll): a 'ground_roll' must be the first phase, or come straight after a 'landing'...` | A second `ground_roll` that doesn't follow a landing that stops. |
| `phase 3 has an unknown type 'clmb'...` | A misspelt phase type. |
| `phase 3 (takeoff): a 'takeoff' must come straight after a 'ground_roll'...` | Another phase between the ground roll and the takeoff, or a takeoff that doesn't follow a touch and go. |
| ``phase 1 (ground_roll): format 2 takes the heading from `start`...`` | A `heading_deg` left on the ground roll or takeoff after updating a format 1 file: the runway heading belongs in `start`. |
| `` `start`, `on_ground`, `runway`: no runway "8" at TJBQ in the runway table (did you mean 08?)... `` | The runway table has no such airport or runway; the message suggests close matches, or lists the airport's runways. |
| `` `start`, `on_ground`, `runway`: the runway table has no elevation for ... `` | OurAirports has no elevation for that runway end: add `elevation_ft` to the `runway` mapping. |
| `phase 5 (speed_ramp): speed_end_mach needs an earlier 'climb' or 'waypoint' phase...` | A Mach `speed_ramp` before any phase has set the altitude. |
| ``phase 3 (climb): `pitch_deg` must not be 0`` | A climb needs a flight-path angle. |
| `YAML syntax error: ...` | The file isn't valid YAML at that line: often a tab, or a missing colon or dash. |
| ``no `simulation_time:` section found`` | The section is missing (no line number). |
