# User guide

This guide explains how to use ins_sim in practice: the desktop app's
controls on this page, then one page per task. If you have not run the app
yet, start with [Your first simulation](../get-started/first-run.md).

| Page | Read it to |
| ---- | ---------- |
| [Reading the results](results.md) | understand every results tab |
| [Writing a mission](missions.md) | fly your own route |
| [Modelling an IMU](imu-specs.md) | simulate your own sensor, from its datasheet |
| [Command-line runs](cli.md) | run simulations without the desktop app |
| [Recipes](recipes.md) | answer common questions: which error dominates, how many trials, which time step |

## The window

![The app after a run](../assets/gui/main_window.png)

The **control panel** on the left holds the settings, from top to bottom:
the mission, the simulation settings, the result tabs to build, the
**Run Simulation** and **Clear results** buttons, and the log. The
**status bar** along the bottom shows a run's stage, its elapsed time and
the progress bar. The **results area** on the right shows one tab per result once
a run finishes. **File → Export results…** saves the results on screen
(see [Saving results](#saving-results)). **Settings → Reset settings to
defaults** puts every
setting back to its default (the packaged mission and IMU spec, 50 trials,
a 0.1 s time step, baro aiding on, the Basic mechanization without
oversampling, and every result tab) and leaves the results on screen.

The app remembers its settings between sessions: the mission and IMU spec,
the trials, the time step, baro aiding, the Advanced options, the result
tabs, and the window's size and position. They are saved when the window
closes, in `ins_sim/ins_sim.ini` in your settings folder (`%APPDATA%` on
Windows, `~/.config` on Linux and macOS). If a remembered mission or IMU
spec has since been deleted, the app selects the default and says so in
the log. Delete the file to start afresh.

## Missions and IMU specs

Every simulation needs two YAML files: a mission, chosen in the
**Trajectory** list, and an IMU spec, chosen in the **IMU spec** list.

The lists show the files in two folders, `trajectories` and `imu_specs`,
that the app creates next to itself the first time it starts:

| How you run the app | Where the folders are |
| ------------------- | --------------------- |
| The downloaded app | In the app's own folder, beside `ins_sim.exe` or `ins_sim` |
| From source (`python -m ins_sim.gui`) | In the folder you start it from |
| Either, when that folder is read-only | In `ins_sim` in your home folder |

Each folder starts with a copy of the packaged file: `bqn_departure.yaml`
and `imu_spec.yaml`. To add your own, save a new `.yaml` file in the
folder. The list picks it up the next time you open it, without a restart.
The app never overwrites your files. To get a packaged file back, delete
or rename your copy and restart the app.

A list only shows files that look right: a mission must have a `phases`
section, and an IMU spec must have `gyro` and `accel` sections. **Browse…**
adds a file from anywhere else, for the current session.

How to write the files is the subject of
[Writing a mission](missions.md) and [Modelling an IMU](imu-specs.md).

## Simulation settings

**Monte Carlo iterations** (1–1,000, default 50) is the number of trials.
Each trial flies the same mission with a fresh draw of every sensor error,
and the results are statistics over the trials. More trials give smoother,
more trustworthy statistics but take proportionally longer:
[Recipes](recipes.md#how-many-trials) suggests how many you need.

**Time step (dt)** (0.01–10 s, default 0.1 s) is the interval at which the
truth is sampled and the navigator updates, \(\tau_i\) on the theory
pages. The run time is proportional to the number of steps. As a guide, on
a desktop PC the packaged 77-minute mission takes:

| Time step | One trial | 10 trials | 50 trials |
| --------- | --------- | --------- | --------- |
| 1.0 s | about 0.1 s | about 5 s | about 10 s |
| 0.1 s | about 1 s | about 15 s | about 35 s |

The run times include about 4 s for the covariance analysis, which every
run does once. Long runs, from about a million samples in all (trials ×
samples per trial, such as the default 50 trials at 0.1 s), use every CPU
core: the trials run in parallel, and the covariance analysis alongside
them. The times above are for a laptop with two cores; more cores make
long runs faster still. Shorter runs stay on one core, because starting
the extra processes would take longer than it saves.

A 1 s step is fine for a quick look at how the errors grow. Use 0.1 s for
final numbers.

**Baro altitude aiding** (checked by default) feeds a barometric
altimeter's height into the navigator's height channel. The altimeter errs
as the IMU spec's `baro` block says, or reports the true height if the spec
has none (see [Modelling an IMU](imu-specs.md#the-baro-block)). Without
aiding the height error grows exponentially: try it in
[Your first simulation](../get-started/first-run.md#7-switch-off-the-barometer).
The [Vertical channel](../theory/vertical-channel.md) page explains why.

**Advanced** (collapsed by default; click it to open) holds two settings
that change how the navigation algorithm itself is tested. Leave them
alone to study sensor errors.

- **Truth oversampling** (Off, or 2–100 per step). Off, the perfect IMU's
  outputs are built to match the navigator's basic update exactly, so the
  only errors are the sensors'. Set to N, the mission is built N times per
  time step and the IMU reports averages over each step, as a real
  integrating IMU does. The navigator's own error then shows too. Larger N
  is more faithful but slower to build: N = 10 at a 0.1 s step adds about
  8 s to the run.
- **Mechanization**: *Basic* or *Precision*. The precision update corrects
  for the vehicle turning within each step (coning, sculling and rotation
  corrections) and takes about 1.4 times as long. It belongs with truth
  oversampling: without it, the precision corrections add an error of
  their own. Choosing *Precision* with oversampling Off shows a warning
  below the Advanced section, with a **Use ×10** button that turns
  oversampling on; if you run anyway, the log repeats the note.

With perfect sensors, on the packaged mission at 0.1 s with oversampling at
10, the basic update alone puts the track up to 1.7 km off, and the
precision update about 2 m. The
[Strapdown mechanization](../theory/mechanization.md#precision-mechanization)
page explains the difference.

**Output Visualizations** selects the result tabs to build. Each tab takes
a moment to build when the run finishes, so unchecking the ones you do not
need saves a little time. The **Error Budget** tab, and the dashed
predicted lines on the others, come from a
[covariance analysis](../theory/covariance.md) that the app runs after
the trials; it takes a few seconds.

## Running

**Run Simulation** starts the run in the background, so the window stays
responsive. The trials fill the first 90% of the progress bar, and drawing
the plots fills the rest, also in the background. Beside the progress
bar, the status bar names the stage (building the truth, trial 37 of 50,
the covariance analysis, drawing the plots) and counts the elapsed time;
at the end it shows the run time. Each result tab loads its
plot the first time you open it. The controls are disabled until the run
finishes, and the button becomes **Cancel**: click it, or press Esc, to stop
the run after the current trial. Cancelling while the plots are drawn
stops the run without results. If at least two trials finished, the app asks whether to
show their results; otherwise, or if you decline, the previous results
stay on screen. Closing the window during a run asks whether to stop it first.
**Clear results** removes the result tabs, empties the log and resets the
status bar, leaving the settings as they are. The log reports
the mission's length and duration, the trials at every tenth of the run
(every trial when there are ten or fewer), and the run
time with the final 95th-percentile error. **Run Simulation** first
checks the mission and the IMU spec. If either has a mistake, or a run
fails, a red bar above the results names the problem, with the file and
line where there is one, and the log repeats it; close the bar with its
**✕**. See [Writing a mission](missions.md#when-a-mission-fails-to-load)
for the common mistakes.

A run keeps 15 numbers per sample for every trial, so its memory grows
with trials × samples: the default run needs about 0.3 GB, but 1000 trials
at a 0.01 s time step would need about 56 GB. Before a run whose results
would need more than half of the computer's memory, **Run Simulation**
says how much it needs and asks whether to go ahead; fewer trials or a
larger time step need less.

Cards above the tabs give the run's headline numbers:

| Card | Shows |
| ---- | ----- |
| CEP at 1 h | The Monte Carlo CEP (50th percentile of the horizontal error) at 1 h, and the covariance analysis's predicted CEP beneath it |
| CEP at the end | The same two at the end of the flight, and the flight time |
| CEP drift | The slope of the dashed line on the CEP plot: a straight-line fit to the CEP over the first hour |
| 95% error at the end | The 95th-percentile 3-D position error at the end, in NM and in metres, as in the log |
| Largest error source | The source with the largest share of the predicted horizontal error at the end, as in the Error Budget table |
| Run | The trials completed, the mechanization, the vertical channel and the run time |
| P(success) | One card per [landing](../reference/mission-yaml.md#landing) of the mission, in a row below: the share of the trials within the landing's `assess` limits at its decision height, and beneath it the 95% interval of that share and the covariance analysis's predicted probability |

The numbers match the tables under the CEP and Error Budget tabs. A
flight shorter than an hour has no value at 1 h and no drift. Before a
run, and after **Clear results**, the cards show dashes, and there are no
landing cards.

Every run uses the same random seed, 42, so the same files and settings
always give the same results. On the same mission and time step, changing
the IMU spec changes the results only through that change: see
[Recipes](recipes.md#compare-two-imus-fairly).

## Saving results

The results on screen disappear when the app closes. **File → Export
results…** (Ctrl+E) saves them: choose a folder, and the app writes a new
subfolder in it, named after the mission and the time, such as
`bqn_departure_2026-12-03_141502`. A later export never overwrites an
earlier one. The subfolder holds:

| File | Contents |
| ---- | -------- |
| `results.npz` | Every trial's arrays (`est_r_lb_l`, `est_euler_nb`, `est_L_b`, `est_lambda_b`, `est_v_eb_n`, `est_h_b`, `delta_psi_nb_n`), the 95th-percentile envelope `r95`, the truth as `truth_t`, `truth_L_b` and so on, and the error budget as `budget_t`, `budget_total_var`, `budget_total_cep`, `budget_sources`, `budget_source_var` and `budget_source_cep`. For a mission with landings, also `landing_names`, and each trial's `landing_azimuth` and `landing_elevation` errors [rad] and `landing_success`, of shape (landings, trials). |
| `summary.csv` | The table under the CEP tab, one row per hour. |
| `budget.csv` | The table under the Error Budget tab, one row per hour. |
| `landings.csv` | For a mission with landings, one row per landing: the time at its decision height, its limits, the trials and successes, P(success) with its 95% interval, and the predicted P(success), as numbers from 0 to 1. |
| `config.json` | The run's settings, the seed, the number of trials completed and the ins_sim version. |
| `plots/` | The result pages, which open in a browser; `plotly.min.js` sits beside the folder. |

The default run's export is about 360 MB and takes a second or two; the
controls wait until it is written, and the log names the folder. To load
the arrays in Python:

```python
import numpy as np

with np.load("bqn_departure_2026-12-03_141502/results.npz") as run:
    print(run["est_L_b"].shape)          # (trials, samples)
```

## Session logs

The app writes a log file each time it runs, so there is something to look
at after a run fails or the app crashes. **Help → Open logs folder** shows
the files. They are in a `logs` folder beside `trajectories` (see
[Missions and IMU specs](#missions-and-imu-specs)), named after the time the
app started, such as `ins_sim_2026-12-25_141502.log`. If that folder can't be written, they go
to `ins_sim/logs` in your home folder. The app keeps the last 10 and
deletes older ones when it starts.

A log is plain text, with the time on each line. It holds:

- the versions of ins_sim, its main components and the operating system,
  and the app's folder
- each run's settings: the mission and IMU spec files, the trials, the time
  step, the other options and the seed
- every line of the log panel, including those that **Clear results**
  removed from the window
- the full details (the Python traceback) of a run or an export that
  failed, and of any other error in the app
- warnings from Qt, the library that draws the window
- the steps of cancelling a run and closing the app

If the last session ended unexpectedly, the app says so in a bar above the
results when you next start it, and **Open log** opens that session's log.
It says so once. Ending the app from the Task Manager counts too. A session
that quit normally has *Closed cleanly* as its last line.

After a crash, the last lines show the last step the app reached, usually
followed by where in the code it was. A few kinds of crash end the app too
abruptly to record the second part.

The app never sends the logs anywhere. If you
[report a problem](https://github.com/jorgieo/ins_sim/issues), attach the
log of that session. Your home folder is written as `~`, which leaves out
your user name, but the names of your files and of any folders outside it
do appear, so read the log before you share it. When you run from source,
the crash details at the end can also show full paths.

## Offline use

The app needs no network connection, except for the background tiles of
the **Map** tab, which come from OpenStreetMap. Without a connection the
map still shows the tracks and the error band, on a blank background.
