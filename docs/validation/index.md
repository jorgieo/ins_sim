# Validation

A simulator is only useful if it is right. This page checks ins_sim
against results that can be worked out on paper: the textbook behaviour of
inertial navigation errors, and the defining statistics of the sensor noise
models.

Each check runs the simulator's own code (the same truth generator, IMU
error model and strapdown navigator the app uses) on a scenario simple
enough to have an exact answer, usually a stationary IMU with exactly one
error source. The test suite asserts every agreement on each commit, and
the figures and table below are regenerated from the same scenarios. The
predictions are derived on the Theory pages: the
[INS error model](../theory/error-model.md), the
[Vertical channel](../theory/vertical-channel.md), the
[Strapdown mechanization](../theory/mechanization.md), the
[IMU error model](../theory/imu-errors.md) and the
[Covariance analysis](../theory/covariance.md).

!!! abstract "Key results"
    - Every inertial check agrees with its prediction to within 0.3%, and
      every noise check to within statistical sampling error.
    - Barometer errors reach the INS height exactly as the damping loop's
      transfer function predicts: a bias in full, a drift with a lag, and
      white noise attenuated about sevenfold at a 1 s step.
    - On an integrating IMU's outputs, the coning and sculling drifts of the
      basic mechanization match their closed-form predictions, and the
      precision mechanization cuts each by more than 300 times, again as
      predicted. Its error falls with at least the square of the step.
    - A 0.01 °/h gyro bias starts the position drifting at about 0.6 nmi/h,
      the classic figure for a navigation-grade INS. Over hours the
      Earth-rate loop bends that drift over, and the simulator reproduces
      the bend too.
    - The bias instability in an IMU spec is the datasheet value. ins_sim
      models the in-run bias with a Gauss–Markov process whose spread it
      sets to \(B/0.617\), so the simulated bias's Allan deviation peaks
      at exactly \(B\) (see [Allan deviation](#allan-deviation)).
    - The covariance analysis follows a single navigator trial to within
      1%, and the spreads of 200 Monte Carlo trials of the packaged
      mission lie within the 95% sampling band of its prediction, 32 times
      out of 36.

## Summary

--8<-- "includes/validation_results.md"

## How the checks are set up

The inertial checks use a level IMU at rest at the equator, facing North.
There the vertical component of Earth rate is zero, so the Foucault effect
(Earth rate slowly swapping error between the North and East channels)
vanishes, and the single-axis textbook formulas apply exactly. The truth's
own perfect IMU outputs, plus the one error under test, go through the
navigator:

=== "Code"

    ```python
    --8<-- "tools/validation_scenarios.py:navigate"
    ```

Errors are the estimate minus the truth, resolved along North, East and
Down at the true position: \(\delta\rvec{eb}{n}\) for position and
\(\delta\psivec{nb}{n}\) for attitude (see
[Notation & conventions](../theory/notation.md#errors)). The scenarios live
in `tools/validation_scenarios.py`; the assertions in `tests/validation/`.

## Zero-noise round trip

The truth trajectory's IMU outputs are defined as the exact inverse of the
navigator's update, so feeding them back through the navigator must
reproduce the truth. On the packaged mission the largest difference is a
few times \(10^{-8}\) m, numerical precision. This proves that the truth
generator and the navigator are consistent with each other. It does not
measure how accurately the navigator integrates continuous motion, because
the truth is itself defined by the same discrete steps.

## Schuler oscillation

A tilted INS misreads part of gravity as horizontal acceleration. The
resulting position error moves the computed local vertical, which reduces
the tilt: a pendulum with the Earth's radius as its length, the Schuler
loop. An initial North tilt \(\delta\psi_N(0)\) sets the East channel
oscillating:

$$
\delta r_E(t) = (R_E + h_b)\,\delta\psi_N(0)\,\bigl(1 - \cos\omega_s t\bigr),
\qquad
\omega_s = \sqrt{\frac{g}{R_E + h_b}},
\qquad
T_s = \frac{2\pi}{\omega_s}
$$

where:

- \(\delta r_E\) is the East position error [m];
- \(R_E\) is the transverse radius of curvature and \(h_b\) the height [m];
- \(g\) is the acceleration due to gravity [m/s²];
- \(\omega_s\) is the Schuler frequency [rad/s] and \(T_s\) its period [s].

![East position error from a 20 arcsecond tilt, simulated and predicted](../assets/validation/schuler.png)

A 20″ tilt produces up to 1.3 km of position error, yet the error never
grows past that: it returns to zero every 84.6 minutes.

## Accelerometer bias

A constant accelerometer bias \(b_a\) is balanced, on average, by a tilt
of \(b_a/g\). The position error oscillates about a fixed offset and does
not grow:

$$
\delta r_N(t) = \frac{b_a}{\omega_s^2}\,\bigl(1 - \cos\omega_s t\bigr),
\qquad
\omega_s = \sqrt{\frac{g}{R_N + h_b}}
$$

where \(b_a\) is the North accelerometer bias [m/s²] and \(R_N\) the
meridian radius of curvature [m].

![North position error from a 10 µg accelerometer bias, simulated and predicted](../assets/validation/accel_bias.png)

## Gyro bias

A constant gyro bias \(b_g\) is different: it keeps rotating the computed
attitude, so the position error grows. At first it grows at the rate
\((R_N + h_b)\,b_g\), about 0.6 nmi/h for 0.01 °/h. Over hours a second
loop bends it over. The North position error is a latitude error, which
misresolves Earth rate into a heading error that feeds back into the tilt.
Solving the coupled tilt, heading, velocity and latitude error equations
at the equator gives:

$$
\delta r_N(t) = -(R_N + h_b)\,b_g\,
\frac{\omega_s^2}{\omega_s^2 - \omega_{ie}^2}
\left(\frac{\sin\omega_{ie}t}{\omega_{ie}} - \frac{\sin\omega_s t}{\omega_s}\right)
$$

where \(b_g\) is the East-axis gyro bias [rad/s] and \(\omega_{ie}\) the
Earth rotation rate [rad/s]. While \(\omega_{ie}t\) is small this reduces
to the single-channel result
\(-(R_N + h_b)\,b_g\,(t - \sin\omega_s t/\omega_s)\).

![North position error from a 0.01 °/h gyro bias: simulation, full prediction and single-channel approximation](../assets/validation/gyro_bias.png)

!!! note "The Earth-rate loop is real physics"
    After three hours the single-channel approximation overstates the error
    by about 10%. The simulation follows the full prediction to within
    0.1%: the simulator's rotating-Earth terms produce this coupling
    without being told about it.

## Vertical channel

Gravity weakens with height, so an INS that thinks it is too low also
thinks gravity is too strong, and accelerates downward: the vertical
channel is unstable. With no external height reference, a Down-velocity
error \(\delta v_D(0)\) grows as

$$
\delta h(t) = -\delta v_D(0)\,\tau_v\sinh\frac{t}{\tau_v},
\qquad
\tau_v = \left(\frac{2g}{R_0} - 4\,\omega_{ie}^2\cos^2 L_b\right)^{-1/2}
$$

where \(R_0\) is the equatorial radius [m] and \(L_b\) the latitude [rad].
The \(\omega_{ie}\) term is Coriolis coupling between the Down and East
velocity errors, which slows the divergence slightly. With an ideal
barometer, the third-order damping loop instead holds the error to a
transient of a few tens of metres.

![Height error after a 1 m/s Down-velocity error, free-inertial and with an ideal barometer](../assets/validation/vertical_channel.png)

## Barometer errors

The damping loop pulls the INS height onto the barometer's, errors
included. Linearized, the INS height error is the barometer error \(e\)
passed through the filter

$$
\frac{\delta h_b(s)}{e(s)}
= \frac{K_1 s^2 + K_2 s + K_3}{s^3 + K_1 s^2 + \left(K_2 - 1/\tau_v^2\right)s + K_3}
$$

derived on the [Vertical channel](../theory/vertical-channel.md#barometer-error-model)
page. The checks run each kind of barometer error on its own through the
navigator and compare the height error with that filter's response:

- **A constant 10 m error** must end up in full in the INS height, after
  the filter's step response.
- **A drift**, here one Gauss–Markov realization with a 10 m spread and a
  10-minute correlation time, must be followed with the filter's lag. The
  prediction passes the same realization through the filter.
- **White noise** of density \(N\) must leave a height-error spread of
  \(N\sqrt{\int_0^\infty h(t)^2\,dt}\), where \(h(t)\) is the filter's
  impulse response. The scenario computes the integral exactly from the
  filter's state-space form.

=== "Prediction"

    ```python
    --8<-- "tools/validation_scenarios.py:baro_transfer"
    ```

![INS height error after a 10 m barometer bias, and while it tracks a barometer drift](../assets/validation/baro_tracking.png)

![Spread of the INS height error from white barometer noise, over 200 runs](../assets/validation/baro_noise.png)

## Precision mechanization

These checks feed the navigator the outputs of an integrating IMU, the
averages of the angular rate and specific force over each interval,
computed exactly for motions with a closed form. The basic mechanization
then shows the errors that the
[precision mechanization](../theory/mechanization.md#precision-mechanization)
exists to remove.

**Coning and sculling.** In classical coning, the body's z axis traces a
cone of half-angle \(\beta\) at frequency \(\Omega\). In classical sculling,
the body yaws by \(\theta_0\cos\Omega t\) while accelerating North at
\(A\cos\Omega t\). Both rectify: a rotation that oscillates in phase with a
second rotation, or with a specific force, drives a steady drift along a
third axis. Over each interval, with \(x = \Omega\tau_i\), an update that
treats the increments as constant misses

$$
d_0(x) = \tfrac12\left(x - \sin x\right)
$$

per unit amplitude, and the one-sample-plus-previous correction leaves

$$
d_1(x) = \tfrac12\left(x - \sin x\right) - \tfrac{1}{12}\left(2\sin x - \sin 2x\right)
\approx \frac{x^5}{60}.
$$

The heading therefore drifts at \(-\sin^2\beta\,d(x)/\tau_i\) under
coning, and the East velocity at \(-(\theta_0 A/\Omega)\,d(x)/\tau_i\)
under sculling, with \(d = d_0\) for the basic mechanization and
\(d = d_1\) for the precision one. The derivation keeps the
lowest order in \(\beta\) and \(\theta_0\), which is exact to well within
the checks' tolerance at 1°.

=== "Prediction"

    ```python
    --8<-- "tools/validation_scenarios.py:oscillation_drift"
    ```

![Heading error under coning and East velocity error under sculling, for both mechanizations, with the predicted drifts](../assets/validation/coning_sculling.png)

**The packaged mission.** Built with its truth oversampled ten times per
step, the packaged mission becomes the output of an integrating IMU. With
perfect sensors, the remaining position error is the mechanization's own:

![Horizontal position error with perfect sensors on the packaged mission, basic and precision mechanizations](../assets/validation/mission_mechanizations.png)

The basic mechanization's error grows in every turn, as the rotation term
\(\tfrac12\,\avec{ib}{b}\times\uvec{ib}{b}\) it leaves out predicts. The
precision mechanization stays within a few metres, the floor set by the
truth's own fine step (see
[Integrating IMU](../theory/truth-kinematics.md#integrating-imu)).

**Convergence.** Building every truth at the same fine step and changing
only the IMU interval shows each mechanization's order: the basic error is
proportional to \(\tau_i\), and the precision error falls at least as fast
as \(\tau_i^2\) until it meets the floor.

![Largest horizontal error against the IMU interval, both mechanizations, with first- and second-order reference lines](../assets/validation/mechanization_convergence.png)

## Angle random walk

Gyro white noise integrates into an attitude error whose spread grows with
the square root of time, at a rate set by the angle random walk (ARW)
alone:

$$
\sigma_\theta(t) = \mathrm{ARW}\,\sqrt{t}
$$

The per-sample noise is scaled by \(1/\sqrt{\tau_i}\), so the result does
not depend on the sample interval \(\tau_i\). Both simulations below follow
the same curve.

![Spread of the integrated gyro white noise at two sample intervals](../assets/validation/arw.png)

## Gauss–Markov bias

The in-run bias is a first-order Gauss–Markov process with spread \(\sigma\)
and correlation time \(\tau_c\). It starts in its stationary distribution,
so its spread across runs is \(\sigma\) from the first sample, and its
correlation with itself decays as \(e^{-\Delta t/\tau_c}\).

![Spread across runs, and correlation with the first sample, of a Gauss–Markov gyro bias](../assets/validation/gauss_markov.png)

## Allan deviation

The Allan deviation is how sensor datasheets characterize noise. For white
noise of density \(N\) (the ARW) plus a Gauss–Markov bias it is

$$
\sigma_A^2(T) = \frac{N^2}{T}
+ \frac{\sigma^2\tau_c^2}{T^2}\left(\frac{2T}{\tau_c} - 3
+ 4e^{-T/\tau_c} - e^{-2T/\tau_c}\right)
$$

where \(T\) is the averaging time [s]. The Gauss–Markov term peaks at
\(0.617\,\sigma\) when \(T = 1.89\,\tau_c\). ins_sim sets
\(\sigma = B/0.617\) from the datasheet bias instability \(B\), so the peak
lands on \(B\) itself: 0.01 °/h for the packaged spec. The simulated gyro
reproduces the whole curve across five decades of \(T\).

![Allan deviation of a simulated stationary gyro, with the predicted curve and its two terms](../assets/validation/allan.png)

!!! note "Entering bias instability from a datasheet"
    Enter the `bias_instab_*` values exactly as the datasheet gives them:
    the floor of the sensor's Allan deviation. ins_sim converts each to
    the spread of its Gauss–Markov model, \(\sigma = B/0.617\), so that the
    simulated Allan deviation peaks at \(B\) at an averaging time of
    \(1.89\,\tau_c\). Choose `bias_tau_s` so that the peak falls where the
    datasheet's Allan floor is: \(\tau_c \approx T_\text{floor}/1.89\).

    Some datasheets quote the IEEE 952 bias-instability coefficient rather
    than the floor itself. The floor is 0.664 times that coefficient, so
    multiply by 0.664 before entering it.

## Initial attitude error

Each Monte Carlo trial draws its alignment error from its own random
stream, and the attitude error at the first sample must equal that draw.
`tests/evaluation/test_monte_carlo.py` checks it to \(10^{-12}\) rad.

## Covariance analysis {#covariance-checks}

The [covariance analysis](../theory/covariance.md) predicts the spread of
the navigation errors from a linearized error model. Two checks test it:
one against the navigator, one against the Monte Carlo.

**One trial, no randomness.** A turning, climbing 20-minute flight at
\(\tau_i\) = 0.1 s, with one draw of every constant error of the packaged
IMU spec: alignment, turn-on biases, scale factors, misalignments and the
barometer's scale factor and bias. The same initial errors, propagated by
the covariance analysis's state transition matrices, follow the
navigator's nine errors to within the share of their largest values given
in the table above. Any wrong sign or missing term in the error model
would show here at full size.

**Many trials.** The packaged mission at \(\tau_i\) = 1 s, with every error
source, flown 200 times. The trials' spread of each error is its RMS over
the trials, which the linear model predicts to be centred on zero. With
\(N\) trials it is uncertain by about \(1/\sqrt{2N}\), so 95% of the
ratios to the prediction should lie within \(\pm 1.96/\sqrt{2N}\) = ±0.098
of 1.

![Monte Carlo spread over the predicted spread for all nine errors at four times, with the 95% sampling band](../assets/validation/covariance_ratio.png)

Of the 36 ratios, 32 lie inside the band, a little under the 34 a 95%
band leads one to expect. They lean a few percent above 1 together, because all nine
errors of a trial come from the same few random draws: a few unusually
large draws among these 200 trials raise the spread of many errors at
once. With other seeds the lean goes the other way;
100 trials with seeds 11 and 23 give mean ratios of 0.999 and 0.989.

The CEP is a median, not an RMS, so its check uses an interval that
assumes nothing about how the errors are distributed. The number of
trials below the true median is binomial, \(B(N, \tfrac12)\), so the
sorted trials themselves bound it: with 200 trials, the 86th and 115th
smallest horizontal errors bracket it with 96% confidence. The predicted
CEP at the end of the flight lies inside that interval (table above). The
covariance analysis takes about 3 s for this mission; the 200 trials took
4 minutes.

## Rerunning the checks

```bash
python -m pytest tests/validation             # assert every agreement
python tools/generate_doc_plots.py --validation  # redraw the figures and the table
```

The derivations follow [Groves (2013)](../reference/bibliography.md#groves2013)
and [Titterton & Weston (2004)](../reference/bibliography.md#titterton2004);
the Allan-variance analysis follows
[IEEE Std 952](../reference/bibliography.md#ieee952) and
[El-Sheimy et al. (2008)](../reference/bibliography.md#elsheimy2008).
