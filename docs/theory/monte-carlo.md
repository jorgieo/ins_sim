# Monte Carlo evaluation

One simulated flight shows one possible outcome of one set of sensor
errors. To say how good a navigator is, you need the spread of outcomes
over all the errors its IMU might have. ins_sim estimates that spread
empirically: it flies the same truth trajectory many times, each time with
an independent draw of every sensor and alignment error, and summarizes the
ensemble with statistics such as ±3σ bands and the CEP. Every results tab
in the GUI is such a summary, and the GUI's *Monte Carlo iterations* setting
is the number of trials.

!!! abstract "Key results"
    - Each trial flies the same truth with an independent draw of the
      initial alignment error and of every gyro and accelerometer error,
      through the full nonlinear navigator.
    - Errors are the estimate minus the truth, resolved in NED at the true
      position.
    - At every sample the trials are summarized as a mean with ±3σ bands,
      the CEP (the median horizontal error) and the 95th percentile.
    - With \(N\) trials, an estimated σ is uncertain by about
      \(1/\sqrt{2(N - 1)}\): 10% for 50 trials.

## Physical picture

```mermaid
flowchart TD
    SEED["Seed"] --> T1["Trial 1"]
    SEED --> T2["Trial 2"]
    SEED --> TN["Trial N"]
    T1 --> AL["Alignment error"]
    T1 --> IMU["IMU errors"]
    IMU --> GY["Gyro triad"]
    IMU --> AC["Accelerometer triad"]
```

The navigation error of an INS is random: it depends on the particular
biases, noise and alignment error of a particular run. Running many trials
turns that randomness into a distribution. The spread of that distribution
at each moment is the simulator's measure of performance, and how it grows
with time is the IMU's signature.

Each trial gets its own random stream, split again for each error source.
Every number a trial draws therefore depends only on the seed and on which
trial and source it belongs to.

## The statistics

### Errors

Each trial's errors are formed exactly as defined on
[Notation & conventions](notation.md#errors): the attitude error
\(\delta\psivec{nb}{n}\) (North tilt, East tilt, heading), the velocity error
\(\delta\vvec{eb}{n}\), and the position error \(\delta\rvec{eb}{n}\) in metres
along North, East and Down at the true position.

### Mean and ±3σ bands

For any error component \(x\), with \(x_i(t)\) its value in trial \(i\):

$$
\bar x(t) = \frac{1}{N}\sum_{i=1}^{N} x_i(t),
\qquad
s(t) = \sqrt{\frac{1}{N - 1}\sum_{i=1}^{N}\left(x_i(t) - \bar x(t)\right)^2}
$$

where \(N\) is the number of trials, \(\bar x\) the ensemble mean and \(s\)
the sample standard deviation. The *Attitude Errors*, *Velocity Errors* and
*Position Errors* tabs draw \(\bar x\) and the band \(\bar x \pm 3s\). For a
normally distributed error the band holds 99.7% of trials. Together, the
three components' spreads are the diagonal of the empirical covariance

$$
\mathbf{P}(t) = \frac{1}{N - 1}\sum_{i=1}^{N}
\left(\mathbf{x}_i(t) - \bar{\mathbf{x}}(t)\right)
\left(\mathbf{x}_i(t) - \bar{\mathbf{x}}(t)\right)^{\mathsf T}
$$

### CEP and percentiles

The horizontal radial error of trial \(i\) is
\(\rho_i(t) = \sqrt{\delta r_{N,i}^2 + \delta r_{E,i}^2}\). Its median across
trials is the **circular error probable**:

$$
\mathrm{CEP}(t) = \operatorname{median}_i\,\rho_i(t)
$$

Half of the trials lie inside a circle of that radius. The *CEP* tab fits
a straight line to the CEP over the first hour; its slope, in nautical
miles per hour, is the usual one-number figure of merit for an INS. The
95th percentiles of the horizontal and the vertical error draw the error
tube of the *3D Trajectory* tab, an ellipse around the track as wide as
the first and as tall as the second; the horizontal one also draws the
envelope on the *Map*. The 95th percentile of the 3-D error
\(|\delta\rvec{eb}{n}|\) is the summary's "95% error at the end".

For a circular normal distribution with spread \(\sigma\) on each axis,
\(\mathrm{CEP} = \sigma\sqrt{2\ln 2} \approx 1.18\,\sigma\). ins_sim takes
the median of the trials instead, which assumes nothing about the
distribution.

### Sampling uncertainty

Statistics from \(N\) trials are estimates. The relative uncertainty of an
estimated standard deviation is about \(1/\sqrt{2(N - 1)}\):

| Trials \(N\) | 10 | 20 | 50 | 100 | 200 |
| ------------ | -- | -- | -- | --- | --- |
| Uncertainty of \(s\) | 24% | 16% | 10% | 7% | 5% |

Tails converge more slowly than the middle. With 50 trials the 95th
percentile rests on the two or three largest errors, so the error tube
settles only with more trials than the CEP needs.

### Landing success { #landing-success }

For each [landing](../reference/mission-yaml.md#landing) of a mission, a
run also estimates how likely an aircraft guided by its INS alone would be
to land. The aircraft steers its *estimate* along the planned approach, so
the aircraft itself is off the approach by the opposite of the navigation
error: if the estimate is 20 m too far left, the aircraft is 20 m to the
right.

**The gate.** The error is taken at one point, where the glide path is the
decision height \(h_{DH}\) above the threshold. That is where a pilot must
see the runway or go around, so it is the last point where the guidance
matters. The angles are seen from the aim point, where the glide path at
angle \(\gamma_{GP}\) meets the runway, so the gate is a height \(h_{DH}\)
above it and a ground distance

$$
d = \frac{h_{DH}}{\tan\gamma_{GP}}
$$

out: 1,163 m for 200 ft and 3°.

**The angles.** With the approach on the heading \(\psi_r\), and the
position error \(\delta\rvec{eb}{n} = (\delta r_N, \delta r_E, \delta r_D)\),
the aircraft is a distance \(x\) back along the approach from the aim
point, \(y\) to the right of it and \(z\) above it:

$$
\begin{aligned}
x &= d + \delta r_N\cos\psi_r + \delta r_E\sin\psi_r \\
y &= \delta r_N\sin\psi_r - \delta r_E\cos\psi_r \\
z &= h_{DH} + \delta r_D
\end{aligned}
$$

Its azimuth and elevation errors are

$$
\alpha = \operatorname{atan2}(y, x),
\qquad
\varepsilon = \operatorname{atan2}\!\left(z, \sqrt{x^2 + y^2}\right) - \gamma_{GP}
$$

The trial succeeds when both \(|\alpha|\) and \(|\varepsilon|\) are within
the landing's `assess` limits. The angles are exact, so they hold for
errors larger than \(d\), too: an aircraft that is already past the aim point
has an azimuth error of more than 90°.

**The interval.** The share of successes \(\hat p\) among \(N\) trials
estimates the probability P(success). Its 95% interval is Wilson's score
interval,[^wilson] with \(z\) = 1.96:

$$
\frac{1}{1 + z^2/N}\left(\hat p + \frac{z^2}{2N}
\pm z\sqrt{\frac{\hat p(1 - \hat p)}{N} + \frac{z^2}{4N^2}}\right)
$$

The usual \(\hat p \pm z\sqrt{\hat p(1 - \hat p)/N}\) would have no width
when every trial fails or every one succeeds. Wilson's doesn't: 0 of 50
gives 0% to 7%.

**The prediction.** The [covariance analysis](covariance.md) gives the
covariance \(\mathbf{P}_r\) of \(\delta\rvec{eb}{n}\) at the gate. The
predicted probability is the share of the normal distribution
\(\mathcal{N}(\mathbf{0}, \mathbf{P}_r)\) whose exact angles are within the
limits, summed over 131,072 fixed, evenly spread points, so it is
repeatable. It uses the whole 3 × 3 matrix, because the along-track error
matters as well: an aircraft that is further along than it thinks is above
the glide path.

#### What the default limits mean { #landing-limits }

The defaults are the full-scale needle deflections of an instrument landing
system (ILS). They are a starting point, not a certification standard. At
the default gate of runway 08 at BQN they allow 131 m to either side, and
14 m above or below the glide path.

- **In elevation** the limit is 0.7°. An ILS glide-slope beam is 1.4° wide,
  0.7° to each side, and its transmitter stands near the aim point.[^aim]
- **In azimuth** the limit is as wide as the runway's localizer at the gate.
  A localizer's angle is measured from its antenna, past the *far* end of
  the runway, and it is set to 350 ft (107 m) to either side at the
  threshold,[^aim] but to no more than 3°.[^annex10] The beam widens on the
  way out to the gate.

With the antenna \(D\) from the threshold and the gate \(b\) before it, the
beam reaches \(w\) to either side at the gate. Seen from the aim point, a
distance \(d\) from the gate, that is the limit \(\alpha_{max}\):

$$
w = (D + b)\,\min\!\left(\frac{107\ \text{m}}{D},\ \tan 3°\right),
\qquad
\alpha_{max} = \operatorname{atan}\frac{w}{d}
$$

At runway 08, \(D\) = 3872 m, \(b\) = 872 m and \(d\) = 1163 m give 131 m and
6.4°. The 3° applies to runways shorter than about 5,700 ft (1.7 km).

Two values are assumptions. The antenna is taken to stand 1,000 ft past the
end of the runway: the real distance differs from runway to runway. And a
runway without a length in the runway table, or a landing at a `site`,
counts as 10,000 ft long. The limit changes slowly with the length: 131 m
at 11,700 ft, 134 m at 10,000 ft and 110 m at 3,000 ft.

To use other limits, give them in the landing's
[`assess`](../reference/mission-yaml.md#assess), or once for the whole
mission in its [`defaults`](../reference/mission-yaml.md#defaults).

#### How long an INS can guide a landing

The example [below](#in-the-code) flies straight in to the same runway
from farther and farther out, with the packaged navigation-grade IMU:

```text
--8<-- "docs/examples/landing_success.txt"
```

Two different errors stand in the way:

- **Across the approach**, the error is the INS's own drift. After ten
  minutes its standard deviation is already close to the 131 m limit, and
  it keeps growing.
- **Off the glide path**, the error is about 31 m from the start, twice the
  14 m allowed. That is the [barometer](vertical-channel.md#barometer-error-model),
  which holds the height, so a better IMU doesn't reduce it. Later the
  along-track drift adds to it through the slope of the glide path.

This is why aircraft don't land on inertial guidance alone. The estimate is
most useful for comparing IMUs, or for seeing how soon after losing its
other aids an aircraft would have to land.

### Random streams

The random numbers come from a tree of independent streams, spawned from
the seed: one per trial, then one per error source within the trial (the
alignment error, the gyro triad, the accelerometer triad). Each triad draws
its error terms in a fixed order (see
[IMU error model](imu-errors.md#as-implemented)). Two properties follow:

- A trial's errors do not depend on how many trials run: trial 7 is the
  same whether you run 10 trials or 100. Nor do they depend on how many
  run at once, so long runs can spread their trials over every CPU core
  and still give the same results.
- Changing one error source leaves every other source's realization
  unchanged. Two runs with the same seed and specs that differ only in, say,
  the accelerometer bias therefore differ only because of that bias. These
  *common random numbers* make comparisons sharp with few trials.

The GUI and the command-line tool both use the seed 42, so the same
settings always give the same results.

## As implemented

**1. One trial.** Draw the alignment error, start the navigator from the
truth with that attitude error, generate the noisy IMU outputs and
navigate:

=== "Equation"

    $$
    \Cmat[\hat]{b}{n}(0) = \exp\left(\skew{\delta\psivec{nb}{n}(0)}\right)\Cmat{b}{n}(0),
    \qquad
    \left(\wvec[\tilde]{ib}{b}, \fvec[\tilde]{ib}{b}\right) = \text{IMU}\left(\wvec{ib}{b}, \fvec{ib}{b}\right)
    $$

=== "Code"

    ```python
    --8<-- "ins_sim/evaluation/monte_carlo.py:trial"
    ```

**2. Position error** in metres, at the true position:

=== "Equation"

    $$
    \delta\rvec{eb}{n} =
    \begin{bmatrix}
    (R_N + h_b)\,\delta L_b \\
    (R_E + h_b)\cos L_b\,\delta\lambda_b \\
    -\delta h_b
    \end{bmatrix}
    $$

    to first order. The code takes the length and the direction of the
    geodesic between the two positions, the shortest way over the surface,
    which also holds close to a pole and at any distance. It is found with
    Vincenty's iteration[^vincenty], or by bisection between points almost
    opposite each other on the Earth, where that doesn't converge.

=== "Code"

    ```python
    --8<-- "ins_sim/evaluation/errors.py:position_error"
    ```

=== "Distance over the surface"

    ```python
    --8<-- "ins_sim/core/earth_model.py:horizontal_offset"
    ```

A truth flown in [wander axes](truth-kinematics.md#missions-in-wander-axes) is
navigated in them too, and its errors are resolved in them: see
[Errors](notation.md#errors).

**3. Mean and spread** for the bands:

=== "Equation"

    $$
    \bar x(t) \pm 3\,s(t)
    $$

=== "Code"

    ```python
    --8<-- "ins_sim/gui/figures.py:bands"
    ```

**4. CEP and its growth rate.** The horizontal errors are in nautical miles
and the time in hours:

=== "Equation"

    $$
    \mathrm{CEP}(t) = \operatorname{median}_i\,\rho_i(t),
    \qquad
    \text{rate} = \text{slope of the least-squares line through } \mathrm{CEP}(t),\ t \le 1~\text{h}
    $$

=== "Code"

    ```python
    --8<-- "ins_sim/gui/figures.py:cep"
    ```

**5. Percentile envelope** of the 3-D error:

=== "Equation"

    $$
    r_{95}(t) = \text{95th percentile over the trials of } \left|\delta\rvec{eb}{n}(t)\right|
    $$

=== "Code"

    ```python
    --8<-- "ins_sim/evaluation/monte_carlo.py:percentile"
    ```

**6. Landing success** at each gate. The position error is interpolated
between the samples on either side of the gate:

=== "Angles"

    ```python
    --8<-- "ins_sim/evaluation/landing.py:approach_angles"
    ```

=== "Interval"

    ```python
    --8<-- "ins_sim/evaluation/landing.py:wilson"
    ```

=== "Prediction"

    ```python
    --8<-- "ins_sim/evaluation/landing.py:landing_probability"
    ```

## What it looks like

![North, East and Down position errors with ±3σ bands over 50 trials of the packaged mission](../assets/plots/position_error.png)

The *Position Errors* tab for 50 trials of the packaged mission with the
navigation-grade spec. The mean error stays near zero, because every error
source is zero-mean across trials, while the ±3σ bands grow to about 10 km
North and 5 km East by the end of the 77-minute mission. The Down band
levels off at about ±250 m once the climb ends: it is the barometer's own
error, which the [barometric loop](vertical-channel.md#barometer-error-model)
passes into the height.

![Horizontal error of each of 50 trials over time, with the linear fit to the CEP](../assets/plots/cep.png)

The *CEP* tab for the same run: every trial's horizontal error, and the
straight-line fit to the CEP over the first hour, 1.3 nmi/h. That is close
to what the gyro biases alone predict: the turn-on and in-run biases add
up to about 0.02 °/h per axis, and each 0.01 °/h gives 0.6 nmi/h (see
[INS error model](error-model.md#gyro-bias)).

## Assumptions & limitations

!!! warning "Assumptions & limitations"
    - **Costly and noisy.** Every statistic comes from nonlinear trials,
      so it costs \(N\) full simulations, and it is only as accurate as
      \(N\) allows. The [covariance analysis](covariance.md) predicts the
      same spreads in one pass, without sampling noise, as long as the
      errors stay small; the app draws its prediction as dashed lines.
    - **Sampling error.** Bands from a few trials are noisy, and tails need
      more trials than medians; see the table above.
    - **One trajectory.** Every trial flies the same truth trajectory. Only
      the sensor and alignment errors vary.
    - **Only the modelled errors.** A trial contains only the error sources
      on the [IMU error model](imu-errors.md) page, and the barometer's on
      the [Vertical channel](vertical-channel.md#barometer-error-model) page.
    - **Normality is not assumed, but the bands read best with it.** The
      ±3σ bands hold 99.7% of trials only if the errors are normally
      distributed. The CEP and percentiles make no such assumption.
    - **A landing is judged at one point.** P(success) looks only at the
      position error at the decision height, for an aircraft that follows
      its estimate perfectly. Autopilot errors, wind, the velocity and
      attitude errors, and what happens after the gate are left out.

## In the code

| Quantity | Equation | Implemented in |
| -------- | -------- | -------------- |
| The trials | One trial per stream | [`run_monte_carlo`][ins_sim.evaluation.monte_carlo.run_monte_carlo], [`MonteCarloResult`][ins_sim.evaluation.monte_carlo.MonteCarloResult] |
| Errors | \(\delta\psivec{nb}{n}\), \(\delta\vvec{eb}{n}\), \(\delta\rvec{eb}{n}\) | [`attitude_error`][ins_sim.evaluation.errors.attitude_error], [`velocity_error`][ins_sim.evaluation.errors.velocity_error], [`position_error`][ins_sim.evaluation.errors.position_error]; for a whole run in either frame, [`position_errors`][ins_sim.evaluation.errors.position_errors] and [`velocity_errors`][ins_sim.evaluation.errors.velocity_errors] |
| Percentile envelope | \(r_{95}(t)\) | [`percentile_envelope`][ins_sim.evaluation.monte_carlo.percentile_envelope] |
| Error tube | Horizontal and vertical 95th percentiles | [`tube_envelopes`][ins_sim.evaluation.monte_carlo.tube_envelopes], [`tube_rings`][ins_sim.evaluation.monte_carlo.tube_rings] |
| Landing success | \(\alpha\), \(\varepsilon\), P(success) | [`landing_assessment`][ins_sim.evaluation.landing.landing_assessment], [`landing_prediction`][ins_sim.evaluation.landing.landing_prediction], [`approach_angles`][ins_sim.evaluation.landing.approach_angles], [`wilson_interval`][ins_sim.evaluation.landing.wilson_interval] |
| Bands and CEP | \(\bar x \pm 3s\), \(\mathrm{CEP}(t)\) | `_bands_figure`, `cep_fit` and `figure_cep` in `ins_sim/gui/figures.py` |

This example runs 25 trials of a short flight and summarizes them the way
the GUI does: mean and 3σ for each axis, the CEP and the 95th percentile.
Its exact numbers depend on the random draws, so this page does not show
them:

```python
--8<-- "docs/examples/monte_carlo_stats.py"
```

This one prints the [landing table](#how-long-an-ins-can-guide-a-landing)
above:

```python
--8<-- "docs/examples/landing_success.py"
```

## References

[^wilson]: [Wilson (1927)](../reference/bibliography.md#wilson1927) for the
    score interval of a proportion.
[^vincenty]: [Vincenty (1975)](../reference/bibliography.md#vincenty1975).
[^aim]: [FAA, *Aeronautical Information Manual*](../reference/bibliography.md#faa-aim),
    section 1-1-9, for the widths of the localizer and glide slope.
[^annex10]: [ICAO, *Annex 10*, Volume I](../reference/bibliography.md#icao-annex10),
    section 3.1.3.7.1: the course sector, both sides together, is at most 6°.
