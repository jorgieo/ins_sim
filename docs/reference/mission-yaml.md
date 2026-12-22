# Mission YAML

Every key of a mission file, with its unit and meaning. The
[Writing a mission](../guide/missions.md) guide explains how the simulator
flies a mission, with a worked example.

Angles are in degrees, altitudes in feet above mean sea level, speeds in
knots, run lengths in metres and durations in seconds. ins_sim converts
them all to SI units when it reads the file; the
[Units & constants](units-constants.md) page gives the factors.

## Top level

| Key | Required | Contents |
| --- | -------- | -------- |
| `format` | write `2` | The version of this format the file follows. This page describes format 2. A file without `format` is read as [format 1](#format-1), the format before 0.6.0, and still loads. |
| `name` | no | Free text for your reference. ins_sim does not read it. |
| `description` | no | Free text describing the mission, kept with it. Must be text. |
| `start` | yes | The starting point, on the ground or in the air: see [start](#start). |
| `defaults` | no | Settings that several phases share: see [defaults](#defaults). |
| `simulation_time` | yes | A default time step: see [simulation_time](#simulation_time). |
| `phases` | yes | The flight, as a list of phases flown in order: see [Phases](#phases). |

The app lists a file as a mission only if it has a `phases` key.

## start

It holds exactly one of these:

**`on_ground`**: the mission starts from rest, and its first phase must be
a `ground_roll`. It gives either a site, with these four keys:

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `lat_deg` | yes | ° | Latitude of the starting point, positive north |
| `lon_deg` | yes | ° | Longitude, positive east |
| `elevation_ft` | yes | ft | Elevation of the starting point above mean sea level. With no geoid model, ins_sim uses it as the height above the WGS-84 ellipsoid. |
| `heading_deg` | yes | ° | Runway heading, clockwise from true north, flown by the ground roll and the takeoff |

or a `runway` from the runway table that ships with ins_sim, which gives
the runway end's threshold position, elevation and true heading:

| Key of `runway` | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `airport` | yes | | The airport ident, as [OurAirports](https://ourairports.com/data/) gives it: usually the ICAO code, such as TJBQ |
| `runway` | yes | | The runway end, such as `"08"` or `10L`. Quote an ident that starts with 0: YAML reads `01`–`07` as the numbers 1–7 (dropping the 0, in ins_sim too), and YAML 1.2 readers take `08` and `09` as numbers too. An unquoted single-digit number that isn't a runway at the airport is tried with its leading 0, so `07` still finds runway 07. |
| `elevation_ft` | only where the table has none | ft | Elevation of the runway end above mean sea level. Give it only for a runway end the table has no elevation for; the error says when. |

Idents are matched without regard to case. An unknown airport gets close
matches in the error, and an unknown runway gets the airport's runways. The
table holds about 36,000 open runway ends from OurAirports, which may be
wrong or out of date: use them for simulation only, never for navigation.
A runway end's displaced threshold is applied only where OurAirports lists
one.

**`airborne`**: the mission starts in flight, so it doesn't begin with a
`ground_roll` or `takeoff`; they can follow a [landing](#landing). The flight begins with about 8 seconds of
steady, level flight at the start's heading and speed before the first
phase, so the first sample is exactly the start: the smoothing of a first
turn or climb would otherwise reach back to it.

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `lat_deg` | yes | ° | Latitude of the starting point, positive north |
| `lon_deg` | yes | ° | Longitude, positive east |
| `alt_ft` | yes | ft | Altitude above mean sea level |
| `heading_deg` | yes | ° | Heading |
| `speed_kt` | yes | kt | Speed, above 0 |

```yaml
format: 2
start:
  on_ground:
    lat_deg: 18.4949
    lon_deg: -67.1294
    elevation_ft: 237.0
    heading_deg: 82.0
```

or, from runway 08 at Rafael Hernández Airport:

```yaml
format: 2
start:
  on_ground:
    runway: {airport: TJBQ, runway: "08"}
```

## defaults

Each key is optional, and must be above 0 and below 90.

| Key | Default | Unit | Meaning |
| --- | ------- | ---- | ------- |
| `bank_angle_deg` | 25 | ° | Bank angle of the turn onto each waypoint leg |
| `max_climb_angle_deg` | 15 | ° | Steepest climb on a waypoint leg or a pattern's [`exit`](#pattern-exit) |
| `max_descent_angle_deg` | 6 | ° | Steepest descent on a waypoint leg or a pattern's [`exit`](#pattern-exit) |

## simulation_time

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `dt_s` | see below | s | Time step used when a Python script calls `build_trajectory` without one |

The section must be present. `dt_s` is read only by a script that gives
no time step of its own; the app and the command line always use their
own setting.

## Phases

Each phase is a mapping with a `type` key and the keys of its type. Phases
are flown in the order listed, and each starts from the position, heading,
speed and altitude where the previous one ended.

- When the mission starts on the ground, the **first phase must be a
  `ground_roll`**, and a `takeoff` must come straight after it. A mission
  that starts in the air begins with neither.
- A [`landing`](#landing) ends at rest, rolling, or with the mission. A
  landing that stops may be followed only by a `ground_roll` (a
  stop-and-go), one that touches and goes only by a `takeoff`, and one
  that ends the mission by nothing. No other phase can be a
  `ground_roll`, and a `takeoff` comes only after one of those two.
- Headings are measured clockwise from true north.
- Any phase can have a **`label`**, a short text such as `Hold` that names
  it. An error in the phase quotes it: `phase 4 (waypoint "Hold")`.

### ground_roll

Accelerates steadily from rest at the start, along the runway heading.

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `run_length_m` | yes | m | Distance covered while accelerating |
| `speed_final_kt` | yes | kt | Speed at the end of the roll |

### takeoff

Rotates for lift-off: the pitch rises steadily from level, and the speed
changes steadily, over the phase, on the runway heading.

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `pitch_deg` | yes | ° | Pitch at the end of the phase |
| `speed_kt` | yes | kt | Speed at the end of the phase |
| `duration_s` | yes | s | Duration |

### climb

Climbs, or descends, straight ahead on the current heading at a constant
speed and flight-path angle, until it reaches the target altitude.

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `pitch_deg` | yes | ° | Flight-path angle. Only its size is used: the phase climbs or descends toward `to_altitude_ft`. Must not be 0. |
| `speed_kt` | yes | kt | Speed along the flight path |
| `to_altitude_ft` | yes | ft | Target altitude above mean sea level |

### waypoint

Turns toward the fix at `defaults.bank_angle_deg`, the shorter
way round, then flies straight toward it, levelling off before the
fix if the altitude changes. The leg follows a rhumb line (constant
heading) from the turn exit to the fix. See
[How the simulator flies a plan](../guide/missions.md#how-the-simulator-flies-a-plan).

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `lat_deg` | yes | ° | Latitude of the fix |
| `lon_deg` | yes | ° | Longitude of the fix |
| `alt_ft` | yes | ft | Altitude at the end of the leg, above mean sea level |
| `speed_kt` | no | kt | Speed on the leg, from the end of the turn. Without it, the current speed. |
| `pattern` | no | – | A pattern to fly at the end of the leg, entered at the fix: see below |

The `pattern` block names its `type`: `orbit`, `racetrack`,
`figure_eight` or `raster`. Each starts at the leg's altitude and speed, and each
takes two optional keys:

- `bank_angle_deg`, above 0 and below 90, which with the speed sets their
  turn radius; without it, `defaults.bank_angle_deg`;
- an [`exit`](#pattern-exit), to end at another altitude or speed.

An **`orbit`** flies whole circles, entered at the fix on the course
flown in.

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `type` | yes | – | `orbit` |
| `turns` | yes | – | Number of full circles, a whole number above 0 |
| `direction` | no, default `right` | – | `right` (clockwise seen from above) or `left` |
| `bank_angle_deg` | no, default `defaults.bank_angle_deg` | ° | Bank angle of the circles, above 0 and below 90. With the speed, it sets their radius. |

```yaml
  - type: waypoint
    lat_deg: 18.85
    lon_deg: -66.80
    alt_ft: 15000.0
    pattern:
      type: orbit
      turns: 5
      bank_angle_deg: 30.0
```

A **`racetrack`** flies laps of a hold whose inbound leg ends at the
fix. A lap starts at the fix: a half circle away from the inbound
course, on the side of the turns; the outbound leg, from abeam the fix;
a half circle back; and the inbound leg to the fix. Each lap ends on the
fix. When the aircraft reaches the fix on another course, the first
half circle is replaced by a join: the shortest path of turns and a
straight to the point abeam the fix, on the outbound heading.

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `type` | yes | – | `racetrack` |
| `laps` | yes | – | Number of laps, a whole number above 0 |
| `inbound_course_deg` | no, default the course flown to the fix | ° | Course of the inbound leg, true |
| `leg_time_min` | no, default 1 | min | Time on the outbound leg, from abeam the fix, at the leg's speed |
| `leg_length_nm` | no | NM | Length of the outbound leg, from abeam the fix, in place of `leg_time_min` |
| `turns` | no, default `right` | – | Direction of the turns, `right` or `left` |
| `bank_angle_deg` | no, default `defaults.bank_angle_deg` | ° | Bank angle of the turns, above 0 and below 90 |

Give `leg_time_min` or `leg_length_nm`, not both. The inbound leg is as
long as the outbound one, and a leg time is flown at the leg's speed.
A leg must take at least 10 s at the faster of the pattern's speeds,
the leg's and its `exit` speed, so the aircraft rolls level between the
turns: 0.70 NM at 250 kt.

```yaml
  - type: waypoint
    lat_deg: 18.70
    lon_deg: -66.90
    alt_ft: 10000.0
    pattern:
      type: racetrack
      inbound_course_deg: 90.0
      leg_length_nm: 4.0
      turns: left
      laps: 2
```

A **`figure_eight`** flies loops through the fix. Two circles touch at
the fix, one on each side of the axis, and each loop goes through the
fix on the axis heading, around a full circle the `first_turn` way, back
through the fix, and around the other circle the other way. When the
aircraft reaches the fix on another course, it first joins: the
shortest path of turns and a straight to two turn radii short of the
fix on the axis, then straight to the fix.

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `type` | yes | – | `figure_eight` |
| `loops` | yes | – | Number of loops of two circles, a whole number above 0 |
| `axis_deg` | no, default the course flown to the fix | ° | Heading through the fix, true |
| `first_turn` | no, default `right` | – | Direction of the first circle, `right` or `left` |
| `bank_angle_deg` | no, default `defaults.bank_angle_deg` | ° | Bank angle of the circles, above 0 and below 90 |

```yaml
    pattern:
      type: figure_eight
      axis_deg: 0.0
      loops: 2
      first_turn: left
```

A **`raster`** flies a survey of parallel lines. The first line starts
at the fix on the track, and each line after it is flown the other way,
`line_spacing_m` to the `first_turn` side of the last, so the turns
alternate. When the lines are at least two turn radii apart, a turn
onto a line is a U-turn: a quarter circle, a straight across, and a
quarter circle. When they are closer, it is a bulb turn: a turn away
from the next line first, then around and onto it. Every line covers
the whole length, from abeam the fix to `line_length_nm` along the
track. When the aircraft reaches the fix on another course, it first
joins, as for a figure-eight.

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `type` | yes | – | `raster` |
| `lines` | yes | – | Number of lines, a whole number above 0 |
| `line_length_nm` | yes | NM | Length of a line, above 0 |
| `line_spacing_m` | yes | m | Distance between neighbouring lines, above 0 |
| `track_deg` | no, default the course flown to the fix | ° | Heading of the first line, true |
| `first_turn` | no, default `right` | – | Direction of the first turn, and the side of the second line, `right` or `left` |
| `bank_angle_deg` | no, default `defaults.bank_angle_deg` | ° | Bank angle of the turns, above 0 and below 90 |

The pattern ends at the end of its last line, on the track's heading
or its reverse. A line must take at least 10 s at the faster of the
pattern's speeds, as a racetrack's leg must.

```yaml
    pattern:
      type: raster
      track_deg: 90.0
      line_length_nm: 8.0
      line_spacing_m: 1500.0
      lines: 6
      first_turn: left
```

#### exit { #pattern-exit }

A pattern's `exit` gives the altitude and speed it ends on: back at the
fix, or at the end of a raster's last line. Without it, the pattern keeps the leg's altitude and speed.

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `alt_ft` | one or both | ft | Altitude at the end, above mean sea level |
| `speed_kt` | one or both | kt | Speed at the end, above 0 |
| `change` | no, default `spread` | – | `spread`: spread the change over the pattern, allowing level flight at entry. `last_leg`: hold the leg's altitude and speed until the last leg, an orbit's or a figure-eight's last circle, a racetrack's last inbound leg or a raster's last line, and change over that. |

The altitude changes at a steady flight-path angle, and the speed
steadily in time. The turns are sized for the faster of the two speeds
at the bank angle, so the bank never exceeds it.

The climb or descent must be no steeper than
`defaults.max_climb_angle_deg` or `max_descent_angle_deg`. The angle is
taken over the pattern's nominal length, at the radius of its faster
speed: an orbit's circles, a racetrack's laps of two half circles and
two legs, a figure-eight's loops of two circles, or a raster's lines
without the turns between them, without a join; with `last_leg`, one
circle, leg or line. A
racetrack's leg time is converted at the speed the waypoint is flown at.

```yaml
    pattern:
      type: racetrack
      laps: 2
      exit:
        alt_ft: 8000.0
        speed_kt: 200.0
```

### speed_ramp

Changes speed steadily over the phase, keeping the heading and altitude.
Give the final speed either in knots or as a Mach number.

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `speed_end_kt` | one of the two | kt | Speed at the end of the phase |
| `speed_end_mach` | one of the two | – | Mach number at the end of the phase. Converted with the speed of sound of the International Standard Atmosphere at the altitude of the last `climb` or `waypoint`, or of an airborne start, so one of those must come first. Used if both keys are given. |
| `duration_s` | yes | s | Duration |

### landing

Flies a straight-in approach to a runway or a site, flares and touches
down past the threshold, then stops, takes off again or ends the mission.
Fixed-wing only; published approach procedures are not modelled.

The aircraft joins the extended centreline at least two turn radii
before the final approach fix (FAF), at `final_length_nm` from the
threshold, and reaches the approach speed and the glide path's altitude
at the FAF, changing both steadily on the way there. If that climb or
descent would be steeper than the `defaults` limits, it joins farther
out, flying a circle first if it must. From the FAF it descends on the
glide path at the approach speed. See
[Landing approach](../theory/truth-kinematics.md#landing-approach).

Past the threshold it flares, out of the glide path to a sink of 2 ft/s,
slowing to the touchdown speed, and touches down `distance_m` past the
threshold. A flare out of the glide path always lands beyond where the
glide path meets the runway, `threshold_crossing_height_ft` ÷
tan(`glide_path_deg`) past the threshold, about 291 m with the defaults.
The closer to that point it lands, the harder it pulls up. So
`distance_m` must give a flare of no more than 0.15 g that starts past
the threshold; the error names the distances that fit, about 353 to
492 m with the defaults. See [Flare](../theory/truth-kinematics.md#flare).

On the runway it holds the runway heading. `stop` slows at
`rollout_decel_mps2` to a stop; when a `ground_roll` follows, it waits
about 8 s at rest first, and rolls again from where it stopped.
`touch_and_go` rolls on at the touchdown speed for about 8 s, then the
`takeoff` follows. `end` ends the mission at touchdown. See
[On the runway](../theory/truth-kinematics.md#on-the-runway).

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `runway` | one of the two | – | A runway end from the runway table, given as in [`start`](#start): `{airport: TJBQ, runway: "08"}`. Its threshold, elevation and true heading are looked up. |
| `site` | one of the two | – | Where to land without a runway: `lat_deg` and `lon_deg` of the threshold, `elevation_ft`, and the landing `heading_deg`, all required |
| `approach` | yes | – | The final, below |
| `touchdown` | yes | – | Where it touches down, and its speed there, below |
| `after_touchdown` | no, default `stop` | – | `stop`: roll out to a stop. `touch_and_go`: take off again, so the next phase must be a `takeoff`. `end`: end the mission at touchdown, so the landing must be the last phase. |
| `rollout_decel_mps2` | no, default 2 | m/s² | Deceleration on the rollout, above 0. Only with `after_touchdown: stop`. |
| `assess` | no | – | The gate and limits of the landing-success estimate, below |

`approach`:

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `speed_kt` | yes | kt | Speed on the final, above 0 |
| `final_length_nm` | no, default 5 | NM | Length of the straight final, from the final approach fix to the threshold, above 0 |
| `glide_path_deg` | no, default 3 | ° | Angle of the glide path, above 0 and no steeper than `defaults.max_descent_angle_deg` |
| `threshold_crossing_height_ft` | no, default 50 | ft | Height of the glide path over the threshold. It must leave room for a [flare](#landing) past the threshold, so 0 is rejected. |

`touchdown`:

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `speed_kt` | yes | kt | Speed at touchdown, above 0 and no faster than the approach speed |
| `distance_m` | no, default 400 | m | Where it touches down, past the threshold along the runway. It must give a flare of no more than 0.15 g that starts past the threshold, above. |

`assess`, all optional. The aim point is where the glide path meets the
runway, a little short of the touchdown, because the flare floats beyond it:

| Key | Default | Unit | Meaning |
| --- | ------- | ---- | ------- |
| `decision_height_ft` | 200 | ft | The gate is where the glide path is this high above the threshold. It must be above the threshold crossing height, and the gate must lie on the final. |
| `azimuth_limit_deg` | 2.5 | ° | Largest azimuth error, seen from the aim point, either side of the final approach course; above 0 and below 90 |
| `elevation_limit_deg` | 0.7 | ° | Largest elevation error, seen from the aim point, above or below the glide path; above 0 and below 90 |

The default limits are about the full-scale deflections of an ILS
localizer and glide slope: a starting point, not a certification
standard.

```yaml
  - type: landing
    label: Home
    runway: {airport: TJBQ, runway: "08"}
    approach:
      final_length_nm: 5.0
      glide_path_deg: 3.0
      speed_kt: 140.0
      threshold_crossing_height_ft: 50.0
    touchdown:
      distance_m: 400.0
      speed_kt: 125.0
    after_touchdown: stop
    rollout_decel_mps2: 2.0
    assess:
      decision_height_ft: 200.0
```

## Errors

The file is checked before it is used, against the rules on this page:
the required sections and keys, numbers where numbers belong, the phase
types and their order, `pitch_deg` not 0 in a `climb`, a whole number of
orbit `turns`, racetrack `laps`, figure-eight `loops` or raster `lines`
above 0, a raster `line_length_nm` and `line_spacing_m` above 0, a
`direction`, racetrack `turns` or `first_turn` of `right` or `left`, at
most one of `leg_time_min` and
`leg_length_nm`, racetrack legs and raster lines of at least 10 s, a
pattern `exit` no steeper than the `defaults` limits, and a landing's
keys, its flare and the phases that may follow it. A mistake
stops the run with a message that names the file, the line and the
problem; keys that this page doesn't list are ignored. The
[Writing a mission](../guide/missions.md#when-a-mission-fails-to-load)
guide lists the common messages.

## Format 1

A file without `format`, or with `format: 1`, is format 1, the format of
ins_sim before 0.6.0. It still loads: ins_sim converts it to format 2 when
it reads it. Format 1 differs in four places:

- **`departure`** in place of `start` and `defaults`, with `lat_deg`,
  `lon_deg`, `alt_ft` (the elevation) and, optionally,
  `nav_bank_angle_deg` (the bank angle, default 25).
- **`heading_deg`** is required on the `ground_roll` and the `takeoff`.
  It becomes the start's heading, so the takeoff's must equal the ground
  roll's.
- Every mission starts on the ground.
- A waypoint circles with a **`loiter`** block in place of `pattern`:
  `n_turns`, `bank_angle_deg` (required) and `direction`. It becomes an
  orbit with the same circles.

To update a format 1 file, add `format: 2`, replace `departure` with
`start: {on_ground: ...}` and `defaults`, move the ground roll's
heading into the start, and turn each `loiter` into
`pattern: {type: orbit, turns: ...}`.

## The packaged mission

The app's default mission, `bqn_departure.yaml`:

```yaml
--8<-- "ins_sim/config/bqn_departure.yaml"
```

In Python, [`build_trajectory`][ins_sim.trajectory.kinematics.build_trajectory]
reads a mission file and returns its truth trajectory, and
[`default_trajectory_path`][ins_sim.config.default_trajectory_path] gives
the path of the packaged one.
