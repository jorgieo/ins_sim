# Writing a mission

A mission file describes a flight the way a pilot would plan it: where it
starts, then a list of phases (take-off, climbs, legs to waypoints,
patterns, speed changes, a landing) in feet, knots and degrees. The
simulator flies the plan smoothly, and the result becomes the truth that
every Monte Carlo trial tries to follow. This page walks through an
example sortie and explains how the simulator flies each part. The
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

## An example: a training sortie

This 70-minute sortie takes off from runway 08 at Rafael Hernández Airport
(BQN), Puerto Rico, surveys a box off the north coast, holds, and lands
back on the same runway:

![The sortie's ground track, with runway 08, the survey box and the hold marked, above its altitude over time](../assets/plots/training_sortie.png)

This is the whole file:

```yaml
--8<-- "docs/examples/missions/training_sortie.yaml"
```

The rest of this section goes through it from top to bottom.

### Before the phases

- **`format: 2`** says which version of the mission format the file
  follows. Files written before 0.6.0, without it, still load; the
  [reference](../reference/mission-yaml.md#format-1) explains the
  differences.
- **`name`** and **`description`** are for your reference; the app lists
  missions by file name.
- **`start`** is the starting point: here at rest on a runway, given by
  name. ins_sim looks up the position of its threshold, its elevation and
  its heading in a [runway table](../reference/mission-yaml.md#runway).
  Quote a runway that starts with 0: YAML reads `07` unquoted as the
  number 7. A mission can also start on a [site](../reference/mission-yaml.md#on_ground)
  that isn't in the table, or [in the air](../reference/mission-yaml.md#airborne).
- **`defaults`** holds settings that several phases share, here the bank
  angle of the turns.
- **`simulation_time`** holds a time step that only a Python script uses,
  and only when it gives no time step of its own. The app and the command
  line always use their own setting.

All headings are true. Runway 08's painted number is magnetic; its true
heading is 72°, which the table gives.

### Take-off and climb

**`phases`** lists the flight, in order. Each phase starts where the
previous one ended, with its position, heading, speed and altitude.

The `ground_roll` accelerates from rest to 150 kt along the runway, the
`takeoff` pitches up to 10° over 20 seconds, and the `climb` goes straight
ahead to 6,000 ft. None of them gives a heading: they fly the runway's.

### The survey

The `waypoint` turns the aircraft toward the corner of the box and flies
straight to it. Its `label`, `Survey box`, names it in error messages. Its
`raster` pattern then flies six lines of 8 NM, 1,500 m apart: the first
on `track_deg`, due east, and each one after it the other way, on the
north side of the last, because `first_turn` is `left`.

The figure shows two things that the file doesn't spell out:

- **The aircraft first joins the pattern.** It reaches the corner flying
  north-north-east, so it turns around to cross the corner again on the
  track.
- **The turns between the lines bulge.** At 180 kt and 25° of bank a
  U-turn is 3.8 km wide, more than the 1,500 m between lines, so each turn
  first swings away from the next line.

### The hold

The second `waypoint` descends to 4,000 ft on its way to the hold, and
speeds up to 200 kt. Its `racetrack` flies two laps with one-minute
outbound legs, each ending with an inbound leg to the fix on
`inbound_course_deg`. The aircraft arrives from the east, almost opposite
to that course, so it joins with a wide turn to the south.

The `exit` ends the pattern at another altitude and speed: here the
aircraft descends to 2,500 ft and slows to 160 kt, spread over the laps.

### The landing

A `speed_ramp` slows the aircraft to 150 kt. The `landing` then does the
rest: the aircraft turns onto the runway's extended centreline, slows to
the approach speed, follows a 3° glide path for the last 5 NM, flares,
touches down 400 m past the threshold at 125 kt, and brakes to a stop.
With another [`after_touchdown`](../reference/mission-yaml.md#after_touchdown)
it can touch and go, or end the mission at touchdown.

`assess` sets the limits by which a run judges the landing: whether an
aircraft guided by its INS alone would be close enough to the glide path
200 ft above the threshold. Expect a very low P(success) here. After 70
minutes the packaged navigation-grade INS is typically off by about 2 km,
and the limits allow about 130 m to either side at that point. An aircraft
would need another aid to land, such as GNSS or an instrument landing
system, neither of which ins_sim models.
[Landings](results.md#landings) explains the result.

### A shorter flight { #a-shorter-flight }

This half-hour flight doesn't land. It uses the two things that the sortie
doesn't: an `orbit`, which circles at the fix, and a leg at the speed that
a `speed_ramp` set. Other pages of these docs use it as their example.

??? example "training_flight.yaml"

    ```yaml
    --8<-- "docs/examples/missions/training_flight.yaml"
    ```

## The phases

| Phase | What the aircraft does |
| ----- | ---------------------- |
| [`ground_roll`](../reference/mission-yaml.md#ground_roll) | Accelerates from rest along the runway. A mission that starts on the ground starts with one; another can follow a landing that stops, from where it stopped. |
| [`takeoff`](../reference/mission-yaml.md#takeoff) | Pitches up from level on the runway heading, while the speed changes. It comes straight after a `ground_roll`, or after a touch and go. |
| [`climb`](../reference/mission-yaml.md#climb) | Climbs straight ahead at a constant speed and flight-path angle to an altitude. If the altitude is lower, it descends instead. |
| [`waypoint`](../reference/mission-yaml.md#waypoint) | Turns toward a fix, then flies straight to it, climbing or descending steadily on the way. It can then fly a pattern. |
| [`speed_ramp`](../reference/mission-yaml.md#speed_ramp) | Changes speed steadily, to a speed in knots or a Mach number, keeping heading and altitude. |
| [`landing`](../reference/mission-yaml.md#landing) | Flies a straight-in approach to a runway or a site, flares and touches down. Then it stops, touches and goes, or ends the mission. |

A waypoint's pattern is one of four:

| Pattern | What it flies from the fix |
| ------- | -------------------------- |
| [`orbit`](../reference/mission-yaml.md#orbit) | Whole circles |
| [`racetrack`](../reference/mission-yaml.md#racetrack) | Laps of a hold whose inbound leg ends at the fix |
| [`figure_eight`](../reference/mission-yaml.md#figure_eight) | Loops of two circles, one on each side of the fix |
| [`raster`](../reference/mission-yaml.md#raster) | Parallel survey lines, back and forth |

Any of them can [`exit`](../reference/mission-yaml.md#pattern-exit) at
another altitude or speed, changed over the whole pattern or on its last
leg.

A Mach number is converted to a speed with the speed of sound of the
International Standard Atmosphere at the altitude the flight has reached:
Mach 0.8 at 15,000 ft is 501 kt. It works up to 20 km (65,616 ft).

## Check a mission before running it

The quickest check is in the app: run 2 trials at a 1 s time step and look
at the **3D Trajectory** and **Map** tabs. The log also reports the
mission's length and duration.

For more detail, this script flies a mission without any navigation. It
reports the time and distance of each phase, the limits, and how close the
track passes each waypoint:

```python
--8<-- "docs/examples/mission_summary.py"
```

For the training sortie it prints:

```text
--8<-- "docs/examples/mission_summary.txt"
```

A waypoint's time and distance include its leg and its pattern. The
aircraft passes within a few metres of both waypoints, and within a few
feet of their planned altitudes.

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
  about 11 km over 1,000 km. For the shortest route, give the waypoint
  `path: great_circle`, or set it for every leg under `defaults`. The
  heading then changes along the leg. To fly near or over a pole, see
  [Near the poles](../reference/mission-yaml.md#near-the-poles).
- **Phases end exactly where they should.** A phase lasts a whole number
  of time steps, so a leg, climb or turn would rarely end exactly on its
  waypoint, altitude or heading. Instead, its speed or turn rate is
  adjusted very slightly, usually by well under 1%, so that it does.
- **The aircraft levels off before a fix.** A waypoint leg reserves
  time for the pitch to settle. If the remaining distance would require
  too steep a climb or descent, or too much vertical acceleration, the
  simulator reports the waypoint and the line with its altitude. Lengthen
  the leg or reduce the height change.
- **Speed changes belong in a `speed_ramp`.** A waypoint's `speed_kt`
  takes effect at the end of its turn, so a large change there is abrupt.
- **A pattern is joined smoothly.** If the aircraft reaches the fix on
  another course than the pattern's, it first flies the shortest path of
  turns and a straight that brings it back over the fix on that course.
- **Transitions are smoothed.** The velocity is smoothed over about two
  seconds, so the bank and pitch change over a few seconds at every phase
  boundary, as in a real aircraft. A mission that starts in the air flies
  about 8 seconds level, at the start's heading and speed, before its first
  phase, so that it starts exactly as its `start` says.
- **Corners are rounded.** The smoothing makes the track cut each corner
  slightly, by a few metres where a turn starts.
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
| ``phase 5 (speed_ramp): `speed_end_mach` can't be converted...`` | A Mach number above 20 km (65,616 ft): give `speed_end_kt` instead. |
| `waypoint 1: leg too short to reach altitude...` | A leg too short for its altitude change. It is found only when the mission is flown, so in the app the run has already started. |
| ``phase 3 (climb): `pitch_deg` must not be 0`` | A climb needs a flight-path angle. |
| `YAML syntax error: ...` | The file isn't valid YAML at that line: often a tab, or a missing colon or dash. |
| ``no `simulation_time:` section found`` | The section is missing (no line number). |
