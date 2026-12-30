# Mission YAML

Every key of a mission file, with its unit, its default and the rules it
must follow. The [Writing a mission](../guide/missions.md) guide explains
how the simulator flies a mission, with a worked example.

This page describes **format 2**, the format since 0.6.0. A file from an
earlier version still loads: see [Format 1](#format-1).

A mission file has this outline:

```text
format: 2
name: ...               # optional
description: ...        # optional
start: ...              # on the ground or in the air
defaults: ...           # optional: bank angle and climb limits
simulation_time: ...
phases:                 # the flight, in order
  - type: ground_roll
    ...
  - type: takeoff
    ...
  - type: waypoint
    ...
    pattern: ...        # optional: an orbit, racetrack, figure-eight or raster
  - type: landing
    ...
    assess: ...         # optional: the limits of the landing-success estimate
```

**Units.** Each key ends in its unit: angles in degrees (`_deg`),
altitudes and elevations in feet above mean sea level (`_ft`), speeds in
knots (`_kt`), long distances in nautical miles (`_nm`), short ones in
metres (`_m`), and times in seconds (`_s`) or minutes (`_min`). ins_sim
converts them all to SI units; [Units & constants](units-constants.md)
gives the factors.

**Headings and courses** are measured clockwise from *true* north. A
runway's painted number and most charts are magnetic: at BQN, runway 08
points 82° magnetic but 72° true. At a pole, where every direction is
south or north, north is taken along the meridian of the `lon_deg` given
there: at the South Pole, `heading_deg: 0` flies away along that meridian,
and at the North Pole it flies straight across from it.

**Positions.** Every `lat_deg` must be between -90 and 90. Exactly ±90, a
pole, needs a mission [flown in wander axes](#near-the-poles).
Every `lon_deg` must be between -180 and 180. A leg can cross the date
line: it goes the shorter way round, so from 179.8 to -179.8 it flies east.

### Near the poles { #near-the-poles }

A mission is flown in North, East and Down axes unless the run asks for
[wander axes](../theory/notation.md#frames), which work everywhere. It is an
option of the run, not a key of the file. From Python:

```python
truth = build_trajectory("polar.yaml", nav_frame="wander").truth
```

`build`, `validate`, `preview_track`, `leg_summary` and `read_mission` take
the same option. `run_monte_carlo` navigates a truth flown this way in the same
axes. The app and `main.py` don't have the option yet, and the covariance
analysis refuses such a truth.

In wander axes:

- a leg on a `great_circle` can start at, end at or cross a pole;
- turns, patterns, climbs and landings keep their shape anywhere;
- a pattern's own course, such as `inbound_course_deg`, is the true course
  at the fix, held from there without turning, so near a pole the heading
  changes along the pattern's legs. A figure-eight or raster reached within
  0.5° of its course starts at the fix, without flying round to join;
- a `rhumb` leg still keeps its true heading. Close to a pole that is a tight
  spiral, and an error once it turns more tightly than `bank_angle_deg`
  allows.

## Top level

| Key | Required | Contents |
| --- | -------- | -------- |
| `format` | yes | `2`. A file without it is read as [format 1](#format-1). |
| `name` | no | Free text for your reference; it doesn't affect the flight |
| `description` | no | Free text describing the mission. Must be text: quote it if it is only a number. |
| `start` | yes | The starting point: see [start](#start) |
| `defaults` | no | Settings that several phases share: see [defaults](#defaults) |
| `simulation_time` | yes | A time step for scripts: see [simulation_time](#simulation_time) |
| `phases` | yes | The flight, as a list of at least one phase: see [Phases](#phases) |

The app lists a file as a mission only if it has a `phases` key.

## start

`start` holds exactly one of [`on_ground`](#on_ground) and
[`airborne`](#airborne).

### on_ground

The mission starts from rest, and its first phase must be a
[`ground_roll`](#ground_roll). Give either a [`runway`](#runway) from the
runway table, or a site, with all four of its keys:

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `runway` | this, or the four below | – | A runway end: the roll starts at its threshold, on its true heading. See [runway](#runway). |
| `lat_deg` | with a site | ° | Latitude, positive north |
| `lon_deg` | with a site | ° | Longitude, positive east |
| `elevation_ft` | with a site | ft | Elevation above mean sea level. With no geoid model, ins_sim uses it as the height above the WGS-84 ellipsoid. |
| `heading_deg` | with a site | ° | Runway heading, true, which the ground roll and the takeoff fly |

=== "A runway by name"

    ```yaml
    start:
      on_ground:
        runway: {airport: TJBQ, runway: "08"}
    ```

=== "A site"

    ```yaml
    start:
      on_ground:
        lat_deg: 18.4900
        lon_deg: -67.1454
        elevation_ft: 237.0
        heading_deg: 72.0
    ```

### runway

Names a runway end in the runway table that ships with ins_sim, in an
`on_ground` start or a [`landing`](#landing). The table gives the
threshold's position, the elevation and the true heading.

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `airport` | yes | – | The airport's ident, as [OurAirports](https://ourairports.com/data/) gives it: usually the ICAO code, such as TJBQ |
| `runway` | yes | – | The runway end's ident, such as `"08"` or `10L` |
| `elevation_ft` | only where the table has none | ft | Elevation of the runway end above mean sea level. The error says when it is needed; where the table has one, giving it is an error. |

- **Quote a runway that starts with 0.** YAML reads an unquoted `07` as
  the number 7, and some YAML readers do the same with `08` and `09`.
  ins_sim tries a single digit that isn't a runway at the airport again
  with its leading 0, so an unquoted `07` still finds runway 07.
- Upper and lower case are the same. For an unknown airport the error
  suggests close matches, and for an unknown runway it lists the
  airport's runways.
- The table holds about 36,000 open runway ends from OurAirports, which
  may be wrong or out of date: **use them for simulation only, never for
  navigation**. A displaced threshold is applied only where OurAirports
  lists one.

### airborne

The mission starts in flight, so its first phase can't be a `ground_roll`
or a `takeoff`. All keys are required.

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `lat_deg` | yes | ° | Latitude, positive north |
| `lon_deg` | yes | ° | Longitude, positive east |
| `alt_ft` | yes | ft | Altitude above mean sea level |
| `heading_deg` | yes | ° | Heading, true |
| `speed_kt` | yes | kt | Speed, above 0 |

```yaml
start:
  airborne:
    lat_deg: 18.5
    lon_deg: -67.0
    alt_ft: 5000.0
    heading_deg: 90.0
    speed_kt: 200.0
```

The aircraft first flies steady and level for about 8 s, a little longer
at time steps near 1 s, so that smoothing the first phase leaves the
starting point exactly as given.

## defaults

Every key is optional. Each number must be above 0, and an angle below 90.

| Key | Default | Unit | Meaning |
| --- | ------- | ---- | ------- |
| `bank_angle_deg` | 25 | ° | Bank angle of the turn onto a waypoint leg, of a landing's turns onto the final, and of a pattern that gives none of its own |
| `max_climb_angle_deg` | 15 | ° | Steepest climb on a waypoint leg, over a pattern's [`exit`](#pattern-exit) and on the way to a landing's final |
| `max_descent_angle_deg` | 6 | ° | Steepest descent on the same, and the steepest `glide_path_deg` of a landing |
| `path` | `rhumb` | – | The path of every waypoint leg that gives none: see [waypoint](#waypoint) |
| `decision_height_ft` | 200 | ft | The gate of every landing whose [`assess`](#assess) gives none |
| `azimuth_limit_deg` | the localizer's width | ° | The azimuth limit of every landing whose `assess` gives none |
| `elevation_limit_deg` | 0.7 | ° | The elevation limit of every landing whose `assess` gives none |

The climb and descent limits don't apply to a [`climb`](#climb) or a [`takeoff`](#takeoff),
which fly the angle they give.

```yaml
defaults:
  bank_angle_deg: 20.0
  max_descent_angle_deg: 4.0
  azimuth_limit_deg: 5.0
```

## simulation_time

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `dt_s` | only for a script that gives no time step | s | Time step, above 0 |

The section must be there, but it can be empty: `simulation_time: {}`.
The app and the command line always use their own time step and ignore
`dt_s`. Only a Python script that calls `build_trajectory` without a time
step uses it.

## Phases

Each phase is a mapping with a `type`, an optional `label`, and the keys
of its type. A phase starts at the position, heading, speed and altitude
where the one before it ended.

| Key | Required | Meaning |
| --- | -------- | ------- |
| `type` | yes | `ground_roll`, `takeoff`, `climb`, `waypoint`, `speed_ramp` or `landing` |
| `label` | no | A short name, such as `Hold`. Must be text. Errors quote it, as in `phase 4 (waypoint "Hold")`, and so do a landing's results. |

### Order of the phases { #phase-order }

| Phase | Where it can come |
| ----- | ----------------- |
| `ground_roll` | First in a mission that starts `on_ground`, where it is required. Otherwise only straight after a `landing` with `after_touchdown: stop`. |
| `takeoff` | Straight after a `ground_roll`, or after a `landing` with `after_touchdown: touch_and_go` |
| `climb`, `waypoint`, `speed_ramp` | Anywhere in the air: not first in a mission that starts `on_ground`, and not straight after a `landing` |
| `landing` | The same. What can follow it depends on its [`after_touchdown`](#after_touchdown). |

### ground_roll

Accelerates steadily from rest, on the runway heading.

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `run_length_m` | yes | m | Distance covered while accelerating, above 0 |
| `speed_final_kt` | yes | kt | Speed at the end of the roll, above 0 |

The heading comes from the `start`, or from the runway of the landing
before it. A `heading_deg` here or in a `takeoff` is an error in format 2.

### takeoff

Lifts off on the runway heading: over the phase, the pitch rises steadily
from level and the speed changes steadily.

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `pitch_deg` | yes | ° | Pitch at the end of the phase |
| `speed_kt` | yes | kt | Speed at the end of the phase, above 0 |
| `duration_s` | yes | s | Duration, above 0 |

```yaml
- type: ground_roll
  run_length_m: 1200.0
  speed_final_kt: 140.0
- type: takeoff
  pitch_deg: 8.0
  speed_kt: 160.0
  duration_s: 8.0
```

### climb

Climbs or descends straight ahead, at a constant speed and flight-path
angle, to an altitude.

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `pitch_deg` | yes | ° | Flight-path angle, not 0. Only its size matters: the phase goes up or down toward `to_altitude_ft`. |
| `speed_kt` | yes | kt | Speed along the flight path, above 0 |
| `to_altitude_ft` | yes | ft | Altitude to reach, above mean sea level |

```yaml
- type: climb
  pitch_deg: 5.0
  speed_kt: 200.0
  to_altitude_ft: 8000.0
```

A climb that comes straight after a waypoint first flies level for about
4 s, so that it doesn't start before the fix.

### waypoint

Turns toward a fix, the shorter way round, at `defaults.bank_angle_deg`,
then flies to it, levelling off before the fix if the altitude changes. It
can then fly a [pattern](#patterns).

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `lat_deg` | yes | ° | Latitude of the fix, positive north |
| `lon_deg` | yes | ° | Longitude of the fix, positive east |
| `alt_ft` | yes | ft | Altitude at the fix, above mean sea level |
| `speed_kt` | no, default the current speed | kt | Speed on the leg, from the end of the turn, above 0 |
| `path` | no, default `defaults.path` | – | `rhumb`, a constant heading, or `great_circle`, the shortest way |
| `pattern` | no | – | A pattern to fly from the fix: see [Patterns](#patterns) |

```yaml
- type: waypoint
  label: Hold
  lat_deg: 18.70
  lon_deg: -66.70
  alt_ft: 6000.0
  speed_kt: 220.0
```

**On a `great_circle` the heading changes along the leg.** The next phase
goes on at the heading the leg ends with. Two such legs are an error, at the
line of the `path`, or of the `lat_deg` without one:

- a leg that passes close to a pole, where its heading would turn faster
  than 0.1 °/s: within about 75 km at 250 kt, and more at higher speeds. In
  [wander axes](#near-the-poles) it is no error;
- a leg to a point almost opposite on the Earth, over 179° away, where the
  shortest way may not be unique.

A landing's way to its final is flown at constant headings, whatever the
`path`, or straight on in wander axes.

**The leg must be long enough for its altitude change.** After the turn,
the aircraft must be able to reach `alt_ft` and level off before the fix,
climbing or descending no more steeply than the `defaults` limits and
pulling up or pushing over by no more than 0.5 g. It must also pass the
fix within 1 m of `alt_ft`. If it can't, the error names the waypoint, counted
among the waypoints only, and the line of its `alt_ft`. Lengthen the leg,
or change altitude by less.

### speed_ramp

Changes speed steadily, keeping the heading and altitude.

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `duration_s` | yes | s | Duration, above 0 |
| `speed_end_kt` | one of the two | kt | Speed at the end, above 0 |
| `speed_end_mach` | one of the two | – | Mach number at the end, above 0. If both are given, this one is used. |

```yaml
- type: speed_ramp
  speed_end_mach: 0.45
  duration_s: 60.0
```

A Mach number is converted with the speed of sound of the International
Standard Atmosphere at the altitude the flight has reached: that of the
last `climb`, `waypoint` or pattern `exit`, of the runway after a
`landing`, or of an airborne start. After an `on_ground` start, a `climb`
or `waypoint` must therefore come first. The altitude must be at most
20 km (65,616 ft), the top of the
[atmosphere ins_sim models](units-constants.md#atmosphere); higher up, give
`speed_end_kt`.

### landing

Flies a straight-in approach to a runway or a site, flares, touches down,
and then stops, takes off again or ends the mission. It is a fixed-wing
landing; published approach procedures are not modelled.

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `runway` | one of the two | – | A runway end from the runway table: see [runway](#runway) |
| `site` | one of the two | – | A place to land without a runway: `lat_deg` and `lon_deg` of the threshold, its `elevation_ft`, and the landing `heading_deg`, all required, as for a [start on a site](#on_ground) |
| `approach` | yes | – | The final: see [approach](#approach) |
| `touchdown` | yes | – | Where and how fast it touches down: see [touchdown](#touchdown) |
| `after_touchdown` | no, default `stop` | – | `stop`, `touch_and_go` or `end`: see [after_touchdown](#after_touchdown) |
| `rollout_decel_mps2` | no, default 2 | m/s² | Deceleration on the rollout, above 0. Only with `after_touchdown: stop`. |
| `assess` | no | – | The gate and limits of the landing-success estimate: see [assess](#assess) |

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
    azimuth_limit_deg: 6.4
    elevation_limit_deg: 0.7
```

Only the runway or site and the two speeds are required; every other value
above is the default, with the azimuth limit rounded.

#### approach

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `speed_kt` | yes | kt | Speed on the final, above 0 |
| `final_length_nm` | no, default 5 | NM | Length of the straight final, from the final approach fix (FAF) to the threshold, above 0 |
| `glide_path_deg` | no, default 3 | ° | Angle of the glide path, above 0 and no steeper than `defaults.max_descent_angle_deg` |
| `threshold_crossing_height_ft` | no, default 50 | ft | Height of the glide path over the threshold. It must leave room for a flare past the threshold, so 0 is rejected. |

The aircraft joins the extended centreline at least two turn radii before
the FAF, and changes to the approach speed and the glide path's altitude
on the way there. If that would be steeper than the `defaults` limits, it
joins farther out, flying a circle first if it must. See
[Landing approach](../theory/truth-kinematics.md#landing-approach).

#### touchdown

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `speed_kt` | yes | kt | Speed at touchdown, above 0 and no faster than the approach speed |
| `distance_m` | no, default 400 | m | Where it touches down, past the threshold along the runway |

The aircraft flares from the glide path to a sink of 2 ft/s, slowing to
the touchdown speed. The flare must fit, which sets these rules:

- **`distance_m` must give a flare that starts past the threshold and
  pulls no more than 0.15 g.** A flare always lands beyond the point where
  the glide path meets the runway, `threshold_crossing_height_ft` ÷
  tan(`glide_path_deg`) past the threshold, 291 m with the defaults. The
  closer to that point it lands, the harder it pulls. In the example above,
  353 to 492 m fit; the error names the range for your landing.
- **The approach must leave room for some flare.** If no distance fits,
  raise the `threshold_crossing_height_ft` or slow the approach.
- **The touchdown speed can't be so slow that sinking at 2 ft/s is as
  steep as the glide path**: about 23 kt on a 3° glide path.

See [Flare](../theory/truth-kinematics.md#flare).

#### after_touchdown

| Value | What the aircraft does | What can follow |
| ----- | ---------------------- | --------------- |
| `stop` (default) | Slows at `rollout_decel_mps2` to a stop. When a phase follows, it waits about 8 s at rest. | Nothing, or a `ground_roll`, which starts where it stopped |
| `touch_and_go` | Rolls on at the touchdown speed for about 8 s | A `takeoff`, which is required |
| `end` | Ends the mission at touchdown | Nothing |

It holds the runway heading throughout. See
[On the runway](../theory/truth-kinematics.md#on-the-runway).

#### assess

A run estimates how likely each landing is to succeed when the aircraft is
guided by its INS alone. It looks at the navigation error at a gate on the
final, and a trial succeeds if it would be within both limits there. The
angles are seen from the aim point, where the glide path meets the runway,
a little short of the touchdown.

Every landing is assessed. A value that `assess` doesn't give comes from the
mission's [`defaults`](#defaults), and from the table below if they don't
give it either. [Landings](../guide/results.md#landings) explains
the results.

| Key | Default | Unit | Meaning |
| --- | ------- | ---- | ------- |
| `decision_height_ft` | 200 | ft | The gate is where the glide path is this high above the threshold. It must be above the `threshold_crossing_height_ft`, and low enough for the gate to be on the final. |
| `azimuth_limit_deg` | the localizer's width | ° | Largest error to either side of the approach, above 0 and below 90 |
| `elevation_limit_deg` | 0.7 | ° | Largest error above or below the glide path, above 0 and below 90 |

The default limits are the full-scale deflections of an ILS localizer and
glide slope: a starting point, not a certification standard. In azimuth the
default is worked out for each landing from the runway's length: 6.4° at
runway 08 at BQN, or 131 m to either side at the gate. For a `site`, or a
runway without a length in the runway table, a length of 10,000 ft is
assumed. See
[What the default limits mean](../theory/monte-carlo.md#landing-limits).

## Patterns

A waypoint's `pattern` is flown from its fix, starting at the leg's
altitude and speed. Every pattern has these keys, besides its own:

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `type` | yes | – | `orbit`, `racetrack`, `figure_eight` or `raster` |
| `bank_angle_deg` | no, default `defaults.bank_angle_deg` | ° | Bank angle of the turns, above 0 and below 90. With the speed, it sets their radius. |
| `exit` | no | – | Another altitude or speed to end at: see [exit](#pattern-exit) |

Directions are `right`, clockwise seen from above, or `left`. A racetrack,
figure-eight or raster can be set on a course of its own. If the aircraft
reaches the fix on another course, it first joins the pattern by the
shortest path of turns and a straight. See
[Patterns](../theory/truth-kinematics.md#patterns) for the geometry.

### orbit

Flies whole circles, entered at the fix on the course flown in, and ends
back at the fix.

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `turns` | yes | – | Number of circles, a whole number above 0 |
| `direction` | no, default `right` | – | `right` or `left` |

```yaml
- type: waypoint
  lat_deg: 18.70
  lon_deg: -66.70
  alt_ft: 6000.0
  pattern:
    type: orbit
    turns: 5
    bank_angle_deg: 30.0
```

### racetrack

Flies laps of a hold whose inbound leg ends at the fix. Each lap is a half
circle away from the inbound course, the outbound leg from abeam the fix,
a half circle back, and the inbound leg to the fix.

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `laps` | yes | – | Number of laps, a whole number above 0 |
| `inbound_course_deg` | no, default the course flown to the fix | ° | Course of the inbound leg, true |
| `leg_time_min` | no, default 1 | min | Time on the outbound leg at the waypoint's speed, above 0. Not with `leg_length_nm`. |
| `leg_length_nm` | no | NM | Length of the outbound leg, above 0, in place of `leg_time_min` |
| `turns` | no, default `right` | – | Direction of the turns, `right` or `left` |

The inbound leg is as long as the outbound one. A leg must take at least
10 s at the faster of the waypoint's speed and the `exit` speed, so that
the aircraft rolls level between the turns: 0.70 NM at 250 kt.

```yaml
- type: waypoint
  lat_deg: 18.70
  lon_deg: -66.70
  alt_ft: 6000.0
  pattern:
    type: racetrack
    inbound_course_deg: 90.0
    leg_length_nm: 4.0
    turns: left
    laps: 2
```

### figure_eight

Flies loops of two circles that touch at the fix, one on each side of the
axis. Each loop passes the fix on the axis heading, flies the first
circle, passes the fix again and flies the other circle the other way.

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `loops` | yes | – | Number of loops of two circles, a whole number above 0 |
| `axis_deg` | no, default the course flown to the fix | ° | Heading through the fix, true |
| `first_turn` | no, default `right` | – | Direction of the first circle, `right` or `left` |

```yaml
- type: waypoint
  lat_deg: 18.70
  lon_deg: -66.70
  alt_ft: 6000.0
  pattern:
    type: figure_eight
    axis_deg: 0.0
    loops: 2
    first_turn: left
```

### raster

Flies a survey of parallel lines, back and forth. The first line starts at
the fix, on the track; each one after it is flown the other way, one
spacing farther to the `first_turn` side. The pattern ends at the end of
the last line, not at the fix.

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `lines` | yes | – | Number of lines, a whole number above 0 |
| `line_length_nm` | yes | NM | Length of a line, above 0 |
| `line_spacing_m` | yes | m | Distance between neighbouring lines, above 0 |
| `track_deg` | no, default the course flown to the fix | ° | Heading of the first line, true |
| `first_turn` | no, default `right` | – | Direction of the first turn, and the side of the second line, `right` or `left` |

A line must take at least 10 s at the faster of the waypoint's speed and
the `exit` speed, as a racetrack's leg must. The lines can be any distance
apart: at two turn radii or more the aircraft makes a U-turn between them,
and closer than that a bulb turn, first turning away from the next line.

```yaml
- type: waypoint
  lat_deg: 18.70
  lon_deg: -66.70
  alt_ft: 6000.0
  pattern:
    type: raster
    track_deg: 90.0
    line_length_nm: 8.0
    line_spacing_m: 1500.0
    lines: 6
    first_turn: left
```

### exit { #pattern-exit }

Ends a pattern at another altitude, speed or both. Without it, the pattern
keeps the waypoint's. Give at least one of `alt_ft` and `speed_kt`.

| Key | Required | Unit | Meaning |
| --- | -------- | ---- | ------- |
| `alt_ft` | one or both | ft | Altitude at the end of the pattern, above mean sea level |
| `speed_kt` | one or both | kt | Speed at the end of the pattern, above 0 |
| `change` | no, default `spread` | – | `spread`: change over the whole pattern. `last_leg`: hold the altitude and speed until the last leg, and change over that. |

The last leg is an orbit's or a figure-eight's last circle, a racetrack's
last inbound leg, or a raster's last line. The turns are sized for the
faster of the two speeds, so the bank angle is never exceeded.

The climb or descent must be no steeper than the `defaults` limits. Its
angle is taken over the length flown while changing:

| Pattern | `spread` | `last_leg` |
| ------- | -------- | ---------- |
| `orbit` | Its circles | One circle |
| `racetrack` | Its laps: two half circles and two legs each | One leg |
| `figure_eight` | Its loops: two circles each | One circle |
| `raster` | Its lines, without the turns between them | One line |

A join isn't counted, and the circles are those of the faster speed.

```yaml
- type: waypoint
  lat_deg: 18.70
  lon_deg: -66.70
  alt_ft: 10000.0
  pattern:
    type: racetrack
    laps: 2
    exit:
      alt_ft: 8000.0
      speed_kt: 180.0
      change: spread
```

## How a mission is checked { #errors }

A mistake stops the run with a message that names the file, the line and
the problem. Most rules on this page are checked when the file is read.
Whether a waypoint's leg is
[long enough for its altitude change](#waypoint) is checked only when the
mission is flown, so in the app that message appears once the run has
started.

Keys that this page doesn't list are ignored. The exceptions are the
[format 1](#format-1) keys, which are errors in a format 2 file. If a
required key is missing and another key looks like it, the message asks
whether that is a misspelling. An optional key that is misspelt is ignored
without a message, and its default is used.

The file should be saved as UTF-8 text. The guide lists the
[common messages](../guide/missions.md#when-a-mission-fails-to-load).

## Format 1

A file without `format`, or with `format: 1`, follows the format of
ins_sim before 0.6.0. ins_sim converts it to format 2 as it reads it, and
flies it the same way. It can't use what format 2 added: an airborne
start, patterns other than an orbit, `defaults` and landings.

To update a file, add `format: 2` and make these changes:

| Format 1 | Format 2 |
| -------- | -------- |
| `departure`: `lat_deg`, `lon_deg` | `start: {on_ground: ...}`: `lat_deg`, `lon_deg` |
| `departure`: `alt_ft` | `start: {on_ground: ...}`: `elevation_ft` |
| `departure`: `nav_bank_angle_deg` (default 25) | `defaults`: `bank_angle_deg` |
| `heading_deg` in the `ground_roll` and again, the same, in the `takeoff` | `start: {on_ground: ...}`: `heading_deg`, once |
| `loiter: {n_turns: 5, bank_angle_deg: 30, direction: left}` in a `waypoint` | `pattern: {type: orbit, turns: 5, bank_angle_deg: 30, direction: left}` |

In format 1 a `loiter`'s `bank_angle_deg` is required, and its
`direction` is `right` by default.

## The packaged mission

The app's default mission, `bqn_departure.yaml`:

```yaml
--8<-- "ins_sim/config/bqn_departure.yaml"
```

In Python, [`build_trajectory`][ins_sim.trajectory.kinematics.build_trajectory]
reads a mission file and returns its truth trajectory, and
[`default_trajectory_path`][ins_sim.config.default_trajectory_path] gives
the path of the packaged one. The
[mission model][ins_sim.config.mission] holds a mission as Python objects
with the same keys.
