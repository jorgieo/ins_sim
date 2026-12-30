# Changelog

All notable changes to ins_sim. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), and the version
numbers [Semantic Versioning](https://semver.org/): before 1.0, a new minor
version may change the API.

## [Unreleased]

### Added

- **Mission `format`, `description` and phase labels.** A mission file can
  say which format it follows (`format: 1` or `2`; without it, 1), carry a
  `description`, and give any phase a `label`. Errors in a labelled phase
  quote it, as in `phase 4 (waypoint "Hold")`. ([#139])
- **A format 2 mission starts at `start`.** In place of `departure`, a
  format 2 file gives `start: {on_ground: ...}`, with the runway heading
  that its ground roll and takeoff fly, or `start: {airborne: ...}` with an
  altitude, heading and speed. An on-ground start must be followed by a
  `ground_roll`, a takeoff must come straight after the ground roll, and
  an airborne start has neither. ([#140])
- **Mission `defaults`, and format 1 files read as format 2.** A format 2
  file can set `bank_angle_deg`, `max_climb_angle_deg` and
  `max_descent_angle_deg` under `defaults` (25°, 15° and 6° when left
  out). A format 1 file still loads: `read_mission` returns it
  converted to format 2, with its `departure` as an on-ground `start` on
  the ground roll's heading and its `nav_bank_angle_deg` as the default
  bank angle. The packaged
  mission and the docs' example are now format 2. A format 1 takeoff must
  come straight after the ground roll, on the same heading. ([#141])
- **Missions that start in the air.** A format 2 mission with an
  `airborne` start is flown from the start's position, altitude, heading
  and speed, with no ground roll. It flies about 8 s of steady, level
  flight before its first phase, so its first sample is exactly the start,
  and the start's altitude sets the speed of sound for a Mach speed ramp
  that comes first. ([#142])
- **A mission model.** `ins_sim.config.mission` holds a mission as
  dataclasses (`Mission`, `Defaults`, `OnGround` with its `Site`,
  `Airborne`, and a class per phase), with the same field names and units
  as the file's keys, and `mission_from_dict` builds one from what
  `read_mission` returns. It has no Qt dependency. ([#144])
- **Writing a mission.** `dump_mission` writes a `Mission` as format 2
  YAML, block style, with its keys in a fixed order and its floats in
  their shortest exact form, so the file reads back to the same mission.
  ([#145])
- **Reading a mission from text.** `read_mission_text(text, name)` reads
  and checks a mission given as YAML text, with the same results and
  errors as `read_mission` gives for a file holding that text; its line
  numbers count from the text's first line. ([#147])
- **Checking and flying a mission in memory.** `validate(mission)` checks
  a mission model against the rules of the mission reference, and
  `build(mission)` flies it; both work from the YAML `dump_mission`
  writes, so a mission and its saved file pass the same rules and give
  the same truth. `build_trajectory_from_config` builds the truth of a
  mission that has already been read, and `build_trajectory` now reads
  the file and calls it. ([#148])
- **A runway table.** ins_sim now ships `ins_sim/data/runways.csv.gz`:
  about 36,000 open runway ends from OurAirports (public domain), each
  with its threshold position (moved past any displaced threshold),
  elevation, true heading and length. `tools/build_runway_table.py`
  builds it from OurAirports' `runways.csv`; the app never goes online
  for it. The table is for simulation only, not for navigation. ([#150])
- **Looking up a runway.** `find_runway(airport, runway)` in
  `ins_sim.config.runways` returns a runway end from the runway table, as
  a `RunwayEnd` with its threshold position, elevation, true heading and
  length. It ignores case; an unknown airport gets close-match
  suggestions, and an unknown runway lists the airport's runways. ([#151])
- **Starting on a runway by name.** An `on_ground` start can give
  `runway: {airport: TJBQ, runway: "08"}` in place of its position,
  elevation and heading, which then come from the runway table; where the
  table has no elevation for that runway end, the reference gives
  `elevation_ft`. YAML reads an unquoted `07` as the number 7, so a
  single-digit runway number that isn't found is tried with its leading 0.
  Errors give the line, with close matches for an unknown airport or
  runway. The mission model keeps the reference as a
  `RunwayRef`, and `dump_mission` writes it back, quoting runway idents
  made of digits. ([#152])
- **Orbits replace loiters, as the first waypoint pattern.** A format 2
  waypoint flies a `pattern` entered at its fix; the first type is
  `orbit`, with `turns`, `direction` and an optional `bank_angle_deg`
  (`defaults.bank_angle_deg` when left out). A format 2 file can no longer
  give a `loiter`; a format 1 file's `loiter` still loads, read as an
  orbit with the same circles, so it flies the same truth. The mission
  model's `Loiter` is now `Orbit`, under `Waypoint.pattern`. The packaged
  and example missions use orbits. ([#154])
- **Racetrack patterns.** A waypoint's `pattern` can be a `racetrack`:
  `laps` of a hold whose inbound leg ends at the fix, on
  `inbound_course_deg` (by default the course flown in), with outbound
  legs of `leg_time_min` (1 by default) or `leg_length_nm`, and `turns`
  to the right or left. Every lap ends on the fix. When the aircraft
  reaches the fix on another course, the first lap starts with a join,
  the shortest path of turns and a straight to abeam the fix. The
  mission model gains `Racetrack`. ([#155])
- **Patterns change altitude and speed.** A pattern's `exit` gives the
  `alt_ft` and `speed_kt` it ends on, changed steadily over the whole
  pattern (`change: spread`, the default) or on its last leg
  (`last_leg`). The climb or descent is checked against
  `defaults.max_climb_angle_deg` and `max_descent_angle_deg`, which are
  now used, with an error naming the pattern. The mission model gains
  `PatternExit`. ([#156])
- **Figure-eight patterns.** A waypoint's `pattern` can be a
  `figure_eight`: `loops` of two circles that touch at the fix, one on
  each side of `axis_deg` (by default the course flown in), turning first
  to the `first_turn` side. The truth crosses the fix on every loop.
  Reaching the fix on another course, the aircraft first joins by the
  shortest path to a run-in on the axis. The mission model gains
  `FigureEight`. ([#158])
- **Raster survey patterns.** A waypoint's `pattern` can be a `raster`:
  `lines` parallel lines of `line_length_nm`, `line_spacing_m` apart,
  the first from the fix on `track_deg` (by default the course flown
  in), each flown the other way, with the second to the `first_turn`
  side. The turns are U-turns, or bulb turns when the lines are closer
  than two turn radii. The truth's lines are parallel and land on their
  spacing within 1 m. The mission model gains `Raster`. ([#159])
- **Pattern legs long enough to fly.** A racetrack's legs and a raster's
  lines must take at least 10 s at the faster of the pattern's speeds,
  so the aircraft rolls level between the turns; the error names the
  pattern, its waypoint and the line, and gives the shortest length.
  ([#160])
- **Landing phases, read and checked.** A mission can now give a
  `landing` on a `runway` from the table or at a `site`, with its
  `approach`, `touchdown`, `after_touchdown` (`stop`, `touch_and_go` or
  `end`), `rollout_decel_mps2` and `assess` limits. A `ground_roll` may
  follow a landing that stops, and a `takeoff` one that touches and
  goes. Each rule is checked with its line; the mission model gains
  `Landing`, `Approach`, `Touchdown` and `LandingAssessment`. ([#162])
- **Landing approaches are flown.** A landing joins the extended
  centreline at least two turn radii before the final approach fix,
  reaching the approach speed and the glide path's altitude there, and
  descends on the glide path to cross the threshold at its crossing
  height. A climb or descent to the fix steeper than the `defaults`
  limits is flown farther out. The truth holds the centreline within
  10 m and the glide path within 0.05°. ([#163])
- **Landings flare and touch down at the aim point.** Past the
  threshold, a landing flares out of the glide path to a sink of about
  2 ft/s, slowing to the touchdown speed, and touches down at
  `touchdown.distance_m`, at the site elevation. The default touchdown
  distance is now 400 m, not 300 m: a flare out of the glide path lands
  beyond where the glide path meets the runway, 291 m past the threshold
  with the defaults. A mission is rejected when its touchdown distance
  needs a flare of more than 0.15 g, or one that starts before the
  threshold, and the error names the distances that fit. The truth's
  velocity smoothing stops where the flare starts. ([#164])
- **Landings stop, touch and go, or end.** After touchdown a landing
  holds the runway heading. With `after_touchdown: stop` it slows at
  `rollout_decel_mps2` to a stop, and a `ground_roll` that follows waits
  about 8 s at rest, then rolls from where it stopped. With
  `touch_and_go` it rolls on at the touchdown speed for about 8 s before
  the `takeoff`. With `end` the mission ends at touchdown. A mission can
  now fly on after a landing. The touchdown stops the 2 ft/s sink in one
  step: a jolt of about v_s/τ, 0.65 g at 0.1 s and 0.10 g at 1 s, and a
  pitch step of under 1°. ([#165])
- **A fast track preview.** `preview_track(mission)` in
  `ins_sim.trajectory.preview` flies a mission for its track only, without
  the attitude and IMU outputs, about three to four times faster than `build`. It
  returns points `dt` apart (1 s by default), which are positions of the
  full truth, with the point each phase starts at and the outline of each
  pattern. ([#168])
- **Leg summaries.** `leg_summary(mission)` gives each phase's horizontal
  distance, duration, and start and end speeds, with the whole flight's
  distance and duration. `preview_track` returns the same summary with its
  track, as `summary`. ([#169])
- **The probability of a successful landing.** `landing_assessment(truth,
  mc)` in `ins_sim.evaluation.landing` takes each Monte Carlo trial's
  position error at a landing's decision-height gate and gives the
  azimuth and elevation errors of an aircraft guided by that estimate,
  seen from where the glide path meets the runway. It returns the angles,
  the share of trials within the landing's `assess` limits, and its 95%
  Wilson interval. The truth of a mission lists its landings' gates as
  `landings`. ([#172])
- **Predicting a landing's success without trials.**
  `landing_prediction(truth, cov)` gives the same probability from a
  covariance analysis, using the position error's full 3×3 covariance at
  the gate and the same angles, along-track error included.
  `CovarianceResult` gains `cov_ND` and `cov_ED`, which its constructor
  now requires, and `cov_delta_r_eb_n`, the whole matrix. ([#173])
- **Landing limits like a real ILS.** Without an `azimuth_limit_deg`, a
  landing is judged by the width of the runway's localizer at the gate,
  131 m to either side at BQN's runway 08. The limits and the decision
  height can also be set once for a whole mission, under `defaults`; a
  landing's own `assess` wins. ([#293])
- **The wander-azimuth frame.** `ins_sim.core.wander` has the rotations and
  rates of a level frame that works at the poles, where North, East and
  Down don't. It is the first step towards flying over the poles.
  ([#276])
- **A navigator for the poles.** `strapdown_navgrade(..., nav_frame="wander")`
  navigates in the wander-azimuth frame, with the basic or the precision
  mechanization, and can start at a pole or cross one. NED stays the
  default, with unchanged results. On the packaged mission the two frames
  agree within 1.3 m with the basic update and 0.3 mm with the precision
  one, at a 0.1 s step. The app can't use it yet. ([#277])
- **A truth trajectory over the poles.** `TruthTrajectory.from_wander_profile`
  flies a velocity profile in wander axes, anywhere on the Earth, and
  `TruthTrajectory.from_spline(..., nav_frame="wander")` flies a spline in
  them. A perfect IMU then gives no error with the basic wander navigator.
  Truths in NED, missions included, don't change. ([#278])
- **Great-circle legs.** A waypoint with `path: great_circle` is flown to by
  the shortest way, not at a constant heading. The path can also be set for
  every leg, under `defaults`; `rhumb` stays the default. In NED, a leg that
  passes too close to a pole is an error. ([#279])
- **Missions at and across the poles.** `build_trajectory(..., nav_frame="wander")`
  flies a mission in wander axes: it can start at a pole, cross it and hold
  over it, and patterns there keep the shape they have elsewhere. `build`,
  `validate`, `read_mission`, `preview_track` and `leg_summary` take the same
  option. NED stays the default, with unchanged results, and its error for a
  position at a pole now names the option. The app can't use it yet, and the
  covariance analysis refuses its truth. ([#280], [#314])
- **Monte Carlo runs over the poles.** `run_monte_carlo` navigates a truth in
  wander axes in the same axes, and `landing_assessment` judges a landing
  there. The new `position_errors` and `velocity_errors` give a run's errors
  in the axes its truth was flown in, with no jump at a pole or the date
  line. In wander axes, `r_lb_l` is now the distance over the surface from
  the start, however far away that is. ([#281], [#316])
- **Position errors are distances over the surface.** `position_error` no
  longer multiplies a longitude difference by cos L_b, which was wrong close
  to a pole. Elsewhere it hardly matters: over 20 trials of the packaged
  mission, the CEP changes by 2 cm at most and the 95th percentile by 10 cm,
  in 2.4 and 4.5 km. The attitude and velocity errors in NED are unchanged.
  ([#281])
- **The South Pole station's runways point the right way.** The runway table
  gave NZSP 02T and 20T true headings of 129° and 309°, 43° and 30° off the
  runway; they are now 171.6° and 278.6°, from the two ends' positions.
  ([#280])
- **Landing cards in the app.** After a run, each of the mission's landings
  has a summary card with its probability of success: the share of the
  trials that succeed, its 95% interval, and the covariance analysis's
  prediction. ([#176])
- **A Landings tab.** It draws each trial's azimuth and elevation errors
  at a landing's decision height, one panel per landing, with the
  landing's limits as a box and the covariance analysis's 95% ellipse.
  `LandingPrediction` gains `cov_angles`, the first-order covariance of
  the two angles. ([#177])
- **Landings in `main.py` and the export.** `main.py` prints each
  landing's probability of success with its 95% interval and the
  prediction. An export of a mission with landings gains `landings.csv`,
  one row per landing, and `results.npz` each trial's angles and outcome
  at every landing. ([#178])
- **An example sortie.** The "Writing a mission"
  guide now walks through `training_sortie.yaml`: a takeoff, a raster
  survey, a racetrack hold with a descent, and a landing. The docs'
  shorter example, `training_flight.yaml`, now starts on BQN's runway 08
  by name; it started mid-field, on the magnetic heading. ([#181])
- **Session logs.** The app writes a log file each time it runs, in a
  `logs` folder beside `trajectories`: the versions, each run's settings,
  every line of the log panel, the full traceback of anything that failed,
  Qt's warnings, and the steps of cancelling and closing. It keeps the
  last 10. The logs stay on your computer, with your home folder written
  as `~`. ([#294])
- **A notice after a crash.** If the last session ended unexpectedly, the
  app says so once at the next start, above the results, with a button
  that opens that session's log. ([#295])
- **Open logs folder**, in the Help menu, shows the session logs in your
  file manager. ([#296])

### Changed

- **Check these when upgrading from 0.5.0.** Mission files without a
  `format` still load, but this release can break or change:
    - **Results.** Nearly every mission's truth changes: legs now reach
      their waypoints and phases end where they should, so don't compare a
      run with one from 0.5.0. A Mach `speed_ramp` above 36,089 ft is also
      faster.
    - **Missions that used to run.** Some are now rejected, with the line:
      a leg too short for its altitude change, a speed, length or duration
      of 0 or less, a latitude or longitude out of range, a Mach number
      above 65,616 ft, and a `takeoff` that doesn't come straight after the
      `ground_roll` on the same heading.
    - **Files moved to `format: 2`.** `departure` becomes `start`, the
      heading moves there from the ground roll and takeoff,
      `nav_bank_angle_deg` becomes `defaults.bank_angle_deg`, and `loiter`
      becomes a `pattern` of type `orbit`.
    - **Scripts that read a mission.** `read_mission` returns format 2 for
      every file, so look for `start` and `pattern` instead of `departure`
      and `loiter`.
    - **Scripts that build a `CovarianceResult`.** It now requires `cov_ND`
      and `cov_ED`.

  The [mission reference](https://jorgieo.github.io/ins_sim/latest/reference/mission-yaml/#format-1)
  lists the differences between the formats. ([#182])
- **The packaged mission starts on runway 08.** It started at BQN's
  reference point, mid-field, on the runway's magnetic heading of 82°. It
  now names its runway, `runway: {airport: TJBQ, runway: "08"}`, so it
  starts at the threshold, 1.8 km farther west, on the true heading of
  72°. The waypoints are the same and the flight is 42 s shorter, so its
  results change slightly: the default run's CEP grows by 1.32 nmi/h
  instead of 1.31. The app keeps a copy already in its `trajectories`
  folder; delete it to get the new one. ([#246])

### Fixed

- **A rare crash at the end of a run.** The app could crash as a run
  finished, failed or was cancelled, because two threads could delete the
  same object at the same moment. ([#297])
- **No worker processes stay behind after a crash.** If the app crashed or
  was killed during a run, the processes that ran the trials stayed open,
  holding hundreds of MB. They now end with the app. ([#301])
- **Waypoint legs reach their waypoints.** A leg's heading and length
  were worked out from where the turn onto it began, on a flat Earth, so
  the track passed kilometres from the fix: 3.5 to 5.6 km on the packaged
  mission, and it ended 13 km from the last waypoint. A leg is now flown
  from where the turn ends, on the WGS-84 rhumb line to the fix, and the
  packaged mission passes within 6 m of every waypoint. Every result on
  the packaged mission changes: the flight is 2 minutes shorter, and its
  errors differ accordingly. ([#135], [#136])
- **Phases end on their waypoint, altitude and heading.** Legs, climbs,
  turns and loiters lasted a whole number of time steps, so each ended up
  to one step short or long: up to 260 m off a waypoint at a 1 s step.
  Their speed or turn rate is now scaled very slightly so that they end
  exactly, and a loiter's last circle closes. The step after a climb also
  climbed once more, which left every later altitude one step's climb
  high, 22 m at a 1 s step. ([#136])
- **The heading holds at low speed.** The truth's heading came from the
  direction of its velocity at every speed, so it pointed north when the
  aircraft stood still, and only a special case kept the first sample on
  the runway heading. Below 1 m/s the heading is now held from the last
  faster sample, and the start of the ground roll takes the heading of its
  first sample above 1 m/s. Results on the packaged missions don't
  change. ([#137])
- **Climbs and descents level off before their waypoint.** The velocity
  smoothing rounds off the end of a climb or descent, so a waypoint there
  was passed high or low: by 3.7 m on the packaged mission, and by tens
  of metres on short legs. The aircraft now levels off before the fix and
  passes every waypoint within 1 m of its altitude. Some missions that
  used to fly are now rejected: a waypoint leg too short to change
  altitude within `defaults.max_climb_angle_deg` (15°),
  `max_descent_angle_deg` (6°) or 0.5 g of vertical acceleration is an
  error that names the waypoint and its line. Lengthen the leg, change
  less altitude or, for an angle error, raise the limit. A format 1 file
  is held to the default limits. Contributed by
  [@C1801SYQ](https://github.com/C1801SYQ). ([#201])
- **Speeds, lengths and positions that can't be flown are errors.** A
  speed, `run_length_m` or `duration_s` of 0 or less in a phase stopped
  the run with an error such as `float division by zero`, and a latitude
  of 95° was flown. So was a start at a pole, with a false jolt of 21 g:
  ins_sim can't fly there. Each is now an error that names the file, line and
  key. A `duration_s: 0`, which used to fly, is one too, as is a longitude
  outside -180° to 180°, such as 200°: write it as -160°. This also
  applies to format 1 files. ([#271])
- **Mach numbers above 36,089 ft.** `speed_end_mach` was converted with an
  air temperature that kept falling with altitude, but in the standard
  atmosphere it is constant from 11 to 20 km. The speed came out too low:
  by 2.3% at 41,000 ft and 4.2% at 45,000 ft. Results change for missions
  with a Mach `speed_ramp` above 36,089 ft; the packaged mission's, at
  15,000 ft, don't. Above 20 km (65,616 ft), where the temperature rises
  again, a Mach number is now an error that names the file and line: give
  `speed_end_kt` there. ([#274])

## [0.5.0] - 2026-12-11

Version 0.5.0 makes the app faster and easier to use. A default run
takes about 35 s instead of about 10 minutes: the navigator is about ten
times faster, and long runs use every CPU core. The window stays
responsive during a run, which can now be cancelled, and while its plots
are drawn. The app also explains mistakes in a mission or IMU spec,
remembers its settings and exports a run's results, and the GUI is now
tested on every push. The Python API only grows: code written for 0.4.0
runs unchanged, and results differ from 0.4.0 only by rounding.

### Added

- **A running simulation can be cancelled.** While a run is active, the
  **Run Simulation** button becomes **Cancel**; click it or press Esc to
  stop the run after the current trial. The app then offers to show the
  results of the trials that finished; if you decline, the previous
  results stay on screen. In Python, `run_monte_carlo` takes
  `should_stop`, a callable that ends the run early and returns the
  trials completed so far. ([#18])
- **A Clear results button**, next to **Run Simulation**. It removes the
  result tabs, empties the log and resets the progress bar; the settings
  stay as they are. ([#41])
- **Settings → Reset settings to defaults** puts the mission, IMU spec,
  trials, time step, baro aiding, the Advanced options and the result tabs
  back to their defaults, and leaves the results on screen. ([#42])
- **A warning when the precision mechanization runs without truth
  oversampling.** That combination makes the precision corrections add an
  error of their own, which can reach kilometres. The warning appears below
  the Advanced section as soon as the settings match it, even with the
  section collapsed, and its **Use ×10** button turns oversampling on.
  ([#36])
- **Mistakes in a mission or IMU spec name the file and line.**
  **Run Simulation** checks both files before the run, against the rules
  of their references, and a problem shows in a red bar above the results
  instead of a *Simulation failed* box, for example
  ``bqn_copy.yaml, line 23: phase 3 (climb) has no `speed_kt` (is `speed_kts` a misspelling of it?)``.
  A run that fails for another reason uses the same bar. The rules that
  were documented but not checked are now enforced: values 0 or more and
  correlation times above 0 in an IMU spec, `pitch_deg` not 0 in a climb,
  a whole number of loiter turns and a `right` or `left` direction. In
  Python, `build_trajectory` and `load_imu_spec` raise the same messages
  as a `ConfigError`, a `ValueError`, instead of a bare `KeyError`; the
  checks are in the new `ins_sim.config.checks`. ([#23])
- **File → Export results…** (Ctrl+E) saves the run on screen into a new
  subfolder of a chosen folder: every trial's arrays, the truth and the
  error budget in `results.npz`, the CEP and Error Budget tables as
  `summary.csv` and `budget.csv`, the settings, seed and version in
  `config.json`, and the result pages under `plots/`. ([#22])
- **Summary cards above the result tabs** give the run's headline
  numbers: the CEP at 1 h and at the end (with the predicted CEP beneath
  each), the CEP drift, the 95% error at the end, the largest error source,
  and the trials, settings and run time. ([#20])
- **The app remembers its settings.** The mission, IMU spec, trials, time
  step, baro aiding, Advanced options, result tabs and the window's size
  and position are saved on close, in `ins_sim/ins_sim.ini` in the user's
  settings folder, and restored at the next start. A remembered file that
  no longer exists falls back to the default. ([#21])
- **A warning before a run that needs too much memory.** When a run's
  results would need more than half of the computer's memory (for example
  1000 trials at a 0.01 s time step, about 58 GB), **Run Simulation** says
  how much and asks before anything is allocated. ([#17])
- **An application icon.** The window, the taskbar and the packaged
  Windows `.exe` show the app's own icon. Contributed by
  [@AbdallahZarif](https://github.com/AbdallahZarif). ([#28])
- **Help → About** shows the versions of ins_sim, Python, Qt, PySide6,
  NumPy, SciPy and Plotly, links to the documentation and the source, and
  the full third-party notices, in the packaged app as well as from source.
  Contributed by [@AbdallahZarif](https://github.com/AbdallahZarif).
  ([#27])
- **The GUI is tested on every push.** A new `gui-tests` CI job installs
  the gui extra and Qt WebEngine's system libraries and runs the offscreen
  window tests (runs, cancelling, closing mid-run, settings, plots, About),
  which the existing job skips without PySide6. Setting
  `INS_SIM_GUI_TESTS=1` also collects the Qt modules, so one that no longer
  imports fails the run. ([#29])
- **A splash screen while the app starts.** The app's icon, name and
  version appear as soon as Qt has started, with the loading stage
  below, instead of nothing for the several seconds (over ten on a first
  launch) the libraries take to load. `python -m ins_sim.gui` and the
  packaged app start through the new `ins_sim.gui.startup` module, which
  needs only Qt. ([#26])

### Changed

- **A status bar shows the run's progress.** Along the bottom of the
  window it names the stage (building the truth, trial 37/50, the
  covariance analysis, drawing the plots), counts the elapsed time and
  holds the progress bar, which moves there from the side panel. The log
  now writes a trial line only at every tenth of the run, so a 50-trial
  run gives 10 lines instead of 50. ([#19])
- **Simulations run 7 to 12 times faster.** The navigator now works on
  plain numbers instead of numpy arrays and scipy rotations at every step.
  A trial of the packaged mission at a 0.1 s step takes about 1 s instead
  of 12 s, so the app's default 50 trials finish in about a minute. The
  results differ from 0.4.0 only by rounding, at most a few parts in
  10¹³. ([#12])
- **Long runs use every CPU core.** From about a million samples in all,
  such as the app's default 50 trials at a 0.1 s step, the trials run in
  parallel processes and the covariance analysis alongside them, with the
  same results as on one core. The default run drops from about a minute
  to about 35 s on a two-core laptop, and further with more cores. In
  Python, `run_monte_carlo` takes `n_workers` (1 by default; None decides
  by the run's length, through the new `choose_n_workers`); `main.py` uses
  every core for long runs. ([#14])
- **The window no longer freezes while the plots are drawn.** The app
  built and wrote the result pages on the window's own thread, which froze
  it for about 11 s after the default run's trials. They are now drawn in
  the background and fill the last tenth of the progress bar. Each tab loads
  its plot the first time it is shown, and keeps its view for the next run
  instead of starting a new one. The CEP tab draws its runs with WebGL.
  ([#16])

### Fixed

- **The app no longer fills the temp folder with plot pages.** Each
  session wrote its plots and a 4.5 MB copy of plotly.js to a new temp
  folder and never removed it. The app now deletes its folder when it
  quits, and on start it removes the folders that earlier sessions left
  behind, including those from older versions. A folder that another
  open window is still using is left alone. ([#11])
- **Closing the window during a run no longer crashes the app.** The app
  asks whether to stop the simulation; if you agree, it stops after the
  current trial and then closes. ([#10])
- **The CEP lines stay visible over many runs.** With hundreds of trials,
  the runs hid the CEP linear fit and the predicted CEP; both now draw on
  top. ([#58])
- **The 3D error tube shows the vertical error as it is.** The tube was a
  circle sized by the 3D error, which is almost all horizontal, so it
  showed kilometres of vertical error where the barometer holds it to
  metres. Its cross-section is now an ellipse: as wide as the 95th
  percentile of the horizontal error and as tall as that of the vertical
  error. The command line's summary figure draws it the same way, and
  `plot_error_tube` takes the vertical envelope as `r95_vertical`. ([#58])
- **Parallel runs can no longer hang on Linux.** The worker processes
  were started by `fork`, Linux's default, which copies the app while
  Qt's threads run, so a worker could inherit a lock nothing would
  release. They now start by `spawn` on every platform, as they always
  did on Windows. ([#124])

[#10]: https://github.com/jorgieo/ins_sim/issues/10
[#11]: https://github.com/jorgieo/ins_sim/issues/11
[#12]: https://github.com/jorgieo/ins_sim/issues/12
[#14]: https://github.com/jorgieo/ins_sim/issues/14
[#16]: https://github.com/jorgieo/ins_sim/issues/16
[#17]: https://github.com/jorgieo/ins_sim/issues/17
[#18]: https://github.com/jorgieo/ins_sim/issues/18
[#19]: https://github.com/jorgieo/ins_sim/issues/19
[#20]: https://github.com/jorgieo/ins_sim/issues/20
[#21]: https://github.com/jorgieo/ins_sim/issues/21
[#22]: https://github.com/jorgieo/ins_sim/issues/22
[#23]: https://github.com/jorgieo/ins_sim/issues/23
[#26]: https://github.com/jorgieo/ins_sim/issues/26
[#27]: https://github.com/jorgieo/ins_sim/issues/27
[#28]: https://github.com/jorgieo/ins_sim/issues/28
[#29]: https://github.com/jorgieo/ins_sim/issues/29
[#36]: https://github.com/jorgieo/ins_sim/issues/36
[#41]: https://github.com/jorgieo/ins_sim/issues/41
[#42]: https://github.com/jorgieo/ins_sim/issues/42
[#58]: https://github.com/jorgieo/ins_sim/issues/58
[#124]: https://github.com/jorgieo/ins_sim/issues/124
[#135]: https://github.com/jorgieo/ins_sim/issues/135
[#136]: https://github.com/jorgieo/ins_sim/issues/136
[#137]: https://github.com/jorgieo/ins_sim/issues/137
[#139]: https://github.com/jorgieo/ins_sim/issues/139
[#140]: https://github.com/jorgieo/ins_sim/issues/140
[#141]: https://github.com/jorgieo/ins_sim/issues/141
[#142]: https://github.com/jorgieo/ins_sim/issues/142
[#144]: https://github.com/jorgieo/ins_sim/issues/144
[#145]: https://github.com/jorgieo/ins_sim/issues/145
[#147]: https://github.com/jorgieo/ins_sim/issues/147
[#148]: https://github.com/jorgieo/ins_sim/issues/148
[#150]: https://github.com/jorgieo/ins_sim/issues/150
[#151]: https://github.com/jorgieo/ins_sim/issues/151
[#152]: https://github.com/jorgieo/ins_sim/issues/152
[#154]: https://github.com/jorgieo/ins_sim/issues/154
[#155]: https://github.com/jorgieo/ins_sim/issues/155
[#156]: https://github.com/jorgieo/ins_sim/issues/156
[#158]: https://github.com/jorgieo/ins_sim/issues/158
[#159]: https://github.com/jorgieo/ins_sim/issues/159
[#160]: https://github.com/jorgieo/ins_sim/issues/160
[#162]: https://github.com/jorgieo/ins_sim/issues/162
[#163]: https://github.com/jorgieo/ins_sim/issues/163
[#164]: https://github.com/jorgieo/ins_sim/issues/164
[#165]: https://github.com/jorgieo/ins_sim/issues/165
[#168]: https://github.com/jorgieo/ins_sim/issues/168
[#169]: https://github.com/jorgieo/ins_sim/issues/169
[#172]: https://github.com/jorgieo/ins_sim/issues/172
[#173]: https://github.com/jorgieo/ins_sim/issues/173
[#176]: https://github.com/jorgieo/ins_sim/issues/176
[#177]: https://github.com/jorgieo/ins_sim/issues/177
[#178]: https://github.com/jorgieo/ins_sim/issues/178
[#201]: https://github.com/jorgieo/ins_sim/issues/201
[#181]: https://github.com/jorgieo/ins_sim/issues/181
[#182]: https://github.com/jorgieo/ins_sim/issues/182
[#246]: https://github.com/jorgieo/ins_sim/issues/246
[#271]: https://github.com/jorgieo/ins_sim/issues/271
[#274]: https://github.com/jorgieo/ins_sim/issues/274
[#276]: https://github.com/jorgieo/ins_sim/issues/276
[#277]: https://github.com/jorgieo/ins_sim/issues/277
[#278]: https://github.com/jorgieo/ins_sim/issues/278
[#279]: https://github.com/jorgieo/ins_sim/issues/279
[#280]: https://github.com/jorgieo/ins_sim/issues/280
[#281]: https://github.com/jorgieo/ins_sim/issues/281
[#293]: https://github.com/jorgieo/ins_sim/issues/293
[#294]: https://github.com/jorgieo/ins_sim/issues/294
[#295]: https://github.com/jorgieo/ins_sim/issues/295
[#296]: https://github.com/jorgieo/ins_sim/issues/296
[#297]: https://github.com/jorgieo/ins_sim/issues/297
[#301]: https://github.com/jorgieo/ins_sim/issues/301
[#314]: https://github.com/jorgieo/ins_sim/issues/314
[#316]: https://github.com/jorgieo/ins_sim/issues/316

## [0.4.0] - 2026-11-23

Version 0.4.0 makes the simulation more realistic and adds a second way
to evaluate a navigator: a barometer that errs like a real one, a
precision navigation algorithm for testing the algorithm itself, and a
covariance analysis that predicts the errors and splits them by source
without random trials. The Python API only grows: code written for 0.3.0
runs unchanged. The app's default results change, because the packaged
IMU spec now has a barometer (see *Changed*).

### Added

- **A barometer error model.** The barometric altimeter that aids the
  vertical channel now errs like a real one: a scale-factor error from
  non-standard air temperature, a static bias from the altimeter setting,
  a weather drift and white noise. An optional `baro` block in the IMU
  spec sets them; without it the barometer is ideal, as before. In Python,
  `IMUSpec.baro` takes a `BaroSpec`, and `generate_baro_samples` draws the
  measurements. Each trial draws its barometer errors from a random stream
  of its own, so they leave the IMU and alignment errors unchanged.
- **A precision mechanization and an integrating IMU**, to test the
  navigation algorithm itself. `strapdown_navgrade(..., mechanization="precision")`
  adds coning, rotation and sculling corrections and a trapezoidal
  position update. `build_trajectory(..., oversample=M)` and
  `TruthTrajectory(..., oversample=M)` build the truth M times per IMU
  interval and give the IMU outputs as averages over each interval, as a
  real integrating IMU reports them. `run_monte_carlo` takes
  `mechanization` too; the app has both under **Advanced**, and
  `main.py` has `--mechanization` and `--oversample`. Both default to the
  previous behaviour, which gives the same results as before.
- **A covariance analysis and an error budget.** `covariance_analysis`
  propagates the covariance of a 43-state linearized error model, with
  every error source of the simulator as a state, along the truth
  trajectory: it predicts the spread of the attitude, velocity and
  position errors and the CEP in one pass. `error_budget` gives each error
  source's share. The app draws the prediction as dashed lines on the CEP,
  attitude, velocity and position tabs and has a new **Error Budget** tab;
  `main.py` prints the budget. The Monte Carlo results are unchanged.

### Changed

- **The packaged IMU spec has a barometer**, typical of an aircraft
  air-data system, so the app's default results differ from 0.3.0. The
  Down position error on the packaged mission grows from under 10 m to
  about 80 m (1σ); the horizontal errors barely change. IMU specs that
  the app has already copied into your `imu_specs` folder keep their
  ideal barometer; add a `baro` block to them, or copy the new default,
  to get the new behaviour.

## [0.3.0] - 2026-11-19

Version 0.3.0 adopts the notation of Groves, *Principles of GNSS, Inertial,
and Multisensor Integrated Navigation Systems* (2nd ed., 2013), in the code
and the documentation, measures and models the navigation errors more
carefully, and adds complete documentation. **The Python API changes, and
results differ from 0.2.0.** The
[Migrating from 0.2](https://jorgieo.github.io/ins_sim/0.3/project/migrating-from-0.2/)
guide lists every change.

### Changed

- **The Python API is renamed after the Groves symbols.** For example,
  `pos_n` becomes `r_lb_l`, `lat`, `lon` and `alt` become `L_b`,
  `lambda_b` and `h_b`, `R_b2n` becomes `C_b_n`, `omega_b` and `f_b`
  become `omega_ib_b` and `f_ib_b`, and `dt` becomes `tau_i`. The radii of
  curvature become `R_N` (meridian) and `R_E` (transverse): in 0.2, `R_N`
  was the transverse radius. Functions that returned tuples return named
  tuples.
- **`run_monte_carlo` returns a `MonteCarloResult`** with seven fields,
  including the new `est_h_b` and `delta_psi_nb_n`, and
  `percentile_envelope` takes the position-error array.
- **Bias instability is the datasheet value**: the floor of the sensor's
  Allan deviation. The spread of the in-run bias is derived from it so
  that the simulated Allan deviation peaks there; for the same IMU spec,
  it is 1.62 times the spread of 0.2. `IMUSpec.gyro_bi_std` and
  `accel_bi_std` become `gyro_bias_instability` and
  `accel_bias_instability`, with the spreads as the new properties
  `gyro_gm_std` and `accel_gm_std`.
- **Attitude errors are the small rotation between the estimated and true
  attitude**, as North tilt, East tilt and heading error, instead of
  differences of roll, pitch and heading. The app's *Attitude Errors* tab
  and the command-line summary show them.
- **Position errors are the latitude, longitude and height errors in
  metres** along North, East and Down at the true position, in every
  result.
- The in-run bias starts at its steady-state spread instead of zero.
- Each trial draws its alignment, gyro and accelerometer errors from
  separate random streams, so changing one error source leaves the
  others' draws unchanged. The same seed draws different errors than in
  0.2.
- The ±3σ bands use the sample standard deviation (dividing by N − 1).
- ins_sim requires NumPy 1.25 or later.
- The Linux downloads use the system's own libraries for graphics, fonts,
  sound and encryption, like other desktop apps, instead of copies from
  the machine that built them.

### Added

- Documentation, with a version selector: tutorials for the app and for
  Python, a user guide, the theory and mathematics of every part of the
  simulator, a validation of the simulator against textbook results, the
  Python API reference, references for the mission and IMU-spec files,
  and a glossary and bibliography.
- IMU specs for a tactical-grade and a MEMS unit, and an example mission,
  in the documentation.
- `ins_sim.evaluation.errors`, with the three error definitions:
  `attitude_error`, `velocity_error` and `position_error`.
- Runnable examples in the docstrings.

### Fixed

- Missions can descend. A waypoint leg to a lower altitude used to stay
  level, and a `climb` phase to a lower altitude climbed.
- A mission whose first phase is not a `ground_roll` fails with a clear
  message instead of `cannot convert float NaN to integer`.
- The stated accuracy of the gravity model's height correction.
- The downloadable app leaves out the Qt modules it does not use, some of
  which Qt offers only under the GPL-3.0, so the downloads are smaller.
- The license notices in the downloadable app also credit the Python
  runtime, PyInstaller's launcher, Microsoft's runtime libraries
  (Windows), ICU (Linux), and the GCC libraries in NumPy and SciPy.
- When Qt WebEngine cannot load, the result tabs say why, naming the
  missing system library, instead of asking to reinstall PySide6. The
  download page lists the libraries the Linux ARM64 build needs.

## [0.2.0] - 2026-07-22

### Added

- A Linux ARM64 build, for the Raspberry Pi 4 and 5 running the 64-bit
  Raspberry Pi OS.
- `trajectories` and `imu_specs` folders next to the app, holding copies
  of the packaged files. Missions and IMU specs saved there appear in the
  app's lists, and **Browse…** opens them.
- A documentation site: download and installation, a user guide and the
  theory, illustrated with figures produced by the simulator.
- Third-party license notices and texts in the downloadable app.

## [0.1.1] - 2026-07-20

### Changed

- A smaller downloadable app: packages the app does not use are left out.

## [0.1.0] - 2026-07-19

The first release.

- A desktop app: choose a mission and an IMU spec, run a Monte Carlo
  ensemble in the background, and explore interactive results: the CEP
  with an hourly percentile table, the attitude, velocity and position
  errors with ±3σ bands, a 3D trajectory with its 95th-percentile error
  tube, and a ground-track map.
- An IMU error model with angle and velocity random walk, Gauss–Markov
  bias drift, turn-on bias, scale-factor and misalignment errors, and
  initial alignment errors.
- A baro-damped or free-inertial vertical channel.
- A command-line run with a summary figure and an interactive map.
- Downloadable apps for Windows and Linux.

[Unreleased]: https://github.com/jorgieo/ins_sim/compare/v0.5.0...HEAD
[0.5.0]: https://github.com/jorgieo/ins_sim/compare/v0.4.0...v0.5.0
[0.4.0]: https://github.com/jorgieo/ins_sim/compare/v0.3.0...v0.4.0
[0.3.0]: https://github.com/jorgieo/ins_sim/compare/v0.2.0...v0.3.0
[0.2.0]: https://github.com/jorgieo/ins_sim/compare/v0.1.1...v0.2.0
[0.1.1]: https://github.com/jorgieo/ins_sim/compare/v0.1.0...v0.1.1
[0.1.0]: https://github.com/jorgieo/ins_sim/releases/tag/v0.1.0
