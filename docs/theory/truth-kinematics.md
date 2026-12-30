# Truth trajectory & ideal IMU

To test a navigator you need to know the right answer. ins_sim builds a
**truth trajectory** from a mission written in YAML: the vehicle's actual
position, velocity and attitude at every sample. It then works out what a
perfect IMU would have measured along that trajectory. Those ideal gyro and
accelerometer outputs feed the [IMU error model](imu-errors.md); the truth
itself is what every navigation error is measured against. The mission you
pick in the GUI is the one this page builds.

!!! abstract "Key results"
    - The mission is assembled phase by phase in metres along North, East
      and Down from the start point. Its velocity is then smoothed, so every
      manoeuvre starts and ends over a few seconds.
    - Each waypoint leg is the rhumb line, a line of constant heading, or
      on request the [great circle](#great-circle-legs), from
      the end of the turn onto it to the waypoint. It is aimed from where
      the truth's own integration puts the end of the turn, so it ends on
      the waypoint.
    - The attitude follows the velocity: the nose points along the flight
      path, and every turn is coordinated. There is no angle of attack, no
      sideslip and no wind.
    - By default the ideal IMU outputs are computed as the exact inverse of
      the navigator's basic update. Fed back through the navigator, they
      reproduce the truth to about \(10^{-8}\) m over the whole mission.
    - The simulator then measures how sensor errors propagate, not how
      accurately the navigator integrates continuous motion.
    - An [oversampled truth](#integrating-imu) instead reports what a real,
      integrating IMU would: the average rates over each interval of a
      motion that is continuous within it. Against it the navigator's own
      integration error shows up.

## Physical picture

```mermaid
flowchart LR
    Y["Mission YAML<br/>phases"] --> V["Velocity profile<br/>v<sub>eb</sub><sup>n</sup>, smoothed"]
    V --> A["Attitude<br/>from velocity"]
    V --> P["Curvilinear position<br/>L<sub>b</sub>, λ<sub>b</sub>, h<sub>b</sub>"]
    A --> I["Ideal IMU outputs<br/>ω<sub>ib</sub><sup>b</sup>, f<sub>ib</sub><sup>b</sup>"]
    P --> I
    V --> I
```

A mission is a list of phases flown one after another: a ground roll, the
takeoff, a climb, legs to waypoints with optional patterns (orbits,
racetracks, figure-eights and rasters), speed changes, and landings. Each
phase produces a stretch of position and velocity in metres from the start
point, in that point's North, East and Down axes:

| Phase | Motion |
| ----- | ------ |
| `ground_roll` | Constant acceleration along the runway heading, up to the rotation speed |
| `takeoff` | Pitch and speed ramp up together over a set time |
| `climb` | Constant speed and flight-path angle, up to a target altitude |
| `waypoint` | A coordinated turn at `defaults.bank_angle_deg` onto the [rhumb line to the waypoint](#waypoint-legs), then a straight or climbing leg along it; optionally a [pattern](#patterns) at the fix, an orbit of whole circles, laps of a racetrack, loops of a figure-eight or the lines of a raster survey, at its own bank angle or `defaults.bank_angle_deg` |
| `speed_ramp` | A linear change of speed, optionally to a Mach number at the standard-atmosphere temperature of the current altitude |
| `landing` | A turn onto the extended centreline and a [glide path](#landing-approach) to the threshold, a [flare](#flare) to touchdown, then a stop or a roll [on the runway](#on-the-runway) |

A turn at speed \(v\) and bank angle \(\phi\) has radius
\(v^2/(g_0\tan\phi)\), with \(g_0\) = 9.80665 m/s². The phases join with
corners in their velocity, so the whole velocity profile is smoothed with a
Gaussian filter of 2 s standard deviation. A roll into a turn then takes
4 to 6 s, as it would in a transport aircraft.

## Continuous-time model

### Attitude from velocity

The truth vehicle flies like an idealized aircraft: its nose points along
its velocity, and it banks exactly as much as a coordinated turn needs.

$$
\psi_{nb} = \operatorname{atan2}\left(v_E,\, v_N\right),
\qquad
\theta_{nb} = \operatorname{atan2}\left(-v_D,\, v_h\right),
\qquad
\phi_{nb} = \operatorname{atan2}\left(v_h\,\dot\psi_{nb},\, g_\text{ref}\right)
$$

where:

- \(\psi_{nb}\), \(\theta_{nb}\) and \(\phi_{nb}\) are the heading, pitch
  and roll [rad];
- \(v_N\), \(v_E\), \(v_D\) are the components of \(\vvec{eb}{n}\), and
  \(v_h = \sqrt{v_N^2 + v_E^2}\) is the horizontal speed [m/s];
- \(\dot\psi_{nb}\) is the rate of change of heading [rad/s];
- \(g_\text{ref}\) is gravity at the departure point [m/s²].

The roll formula is the coordinated-turn condition: the lift, tilted by the
bank angle, supplies the centripetal acceleration \(v_h\dot\psi_{nb}\)
sideways while still balancing gravity. Nothing pushes the aircraft
sideways relative to its own axes, so the lateral accelerometer reads
almost zero, even in a turn.

### What a perfect IMU measures

A perfect gyro triad measures the body's angular rate relative to inertial
space, \(\wvec{ib}{b}\). That is the body's rate relative to the NED frame,
plus the NED frame's own rotation (Earth rate and transport rate):

$$
\wvec{ib}{b} = \wvec{nb}{b} + \Cmat{n}{b}\left(\wvec{ie}{n} + \wvec{en}{n}\right)
$$

A perfect accelerometer triad measures specific force, \(\fvec{ib}{b}\): the
acceleration the vehicle needs, relative to the rotating Earth, plus the
Coriolis and transport terms, minus gravity:

$$
\fvec{ib}{n} = \vvec[\dot]{eb}{n} + \left(2\wvec{ie}{n} + \wvec{en}{n}\right)\times\vvec{eb}{n} - \gvec{b}{n},
\qquad
\fvec{ib}{b} = \Cmat{n}{b}\,\fvec{ib}{n}
$$

where \(\Cmat{n}{b} = (\Cmat{b}{n})^{\mathsf T}\) resolves NED vectors in
body axes, and \(\gvec{b}{n}\) is gravity
(see [Earth & gravity](earth-gravity.md)). These are the
[navigation equations](mechanization.md) solved for the sensor outputs:
given the motion, they return the measurements that would produce it.

## As implemented

The truth is built on the same time grid as the navigator, one sample per
IMU interval \(\tau_i\), and its outputs are written as the exact inverse of
the navigator's discrete update rather than of the continuous equations.

**1. Smoothing.** The phases' velocity profile is low-pass filtered,
except for a landing's [flare](#flare) and its time
[on the runway](#on-the-runway), which are left as they are built:

=== "Equation"

    $$
    \vvec{eb}{n}(t) \leftarrow \left(G_\sigma * \vvec{eb}{n}\right)(t),
    \qquad \sigma = 2~\text{s}
    $$

    where \(G_\sigma\) is a Gaussian kernel and \(*\) is convolution.

=== "Code"

    ```python
    --8<-- "ins_sim/trajectory/kinematics.py:velocity_smoothing"
    ```

**2. Attitude from velocity.** The heading rate is a finite difference of
the sampled heading:

=== "Equation"

    $$
    \psi_{nb} = \operatorname{atan2}(v_E, v_N),
    \quad
    \theta_{nb} = \operatorname{atan2}(-v_D, v_h),
    \quad
    \phi_{nb} = \operatorname{atan2}(v_h\,\dot\psi_{nb},\, g_\text{ref})
    $$

=== "Code"

    ```python
    --8<-- "ins_sim/trajectory/kinematics.py:attitude_from_velocity"
    ```

Below 1 m/s of horizontal speed the velocity's direction says little about
the heading, and nothing at a standstill, so the heading is held from the
last sample above 1 m/s. Samples before the first one, such as the start of
the ground roll, take that sample's heading. With the heading held, its rate
is zero, and so is the roll.

**3. Curvilinear position.** Latitude, longitude and height are integrated
from the velocity, one forward-Euler step per sample, exactly as the
navigator integrates them:

=== "Equation"

    $$
    L_{b,k+1} = L_{b,k} + \frac{v_{N,k}\,\tau_i}{R_N + h_{b,k}},
    \quad
    \lambda_{b,k+1} = \lambda_{b,k} + \frac{v_{E,k}\,\tau_i}{(R_E + h_{b,k})\cos L_{b,k}},
    \quad
    h_{b,k+1} = h_{b,k} - v_{D,k}\,\tau_i
    $$

    with the radii evaluated at \(L_{b,k}\).

=== "Code"

    ```python
    --8<-- "ins_sim/trajectory/kinematics.py:truth_position"
    ```

**4. Specific force.** The velocity's rate of change over each step is a
forward difference, the same difference the navigator's velocity update
will take:

=== "Equation"

    $$
    \fvec{ib}{n}(k) = \frac{\vvec{eb}{n}(k+1) - \vvec{eb}{n}(k)}{\tau_i}
    + \left(2\wvec{ie}{n} + \wvec{en}{n}\right)_k \times \vvec{eb}{n}(k)
    - \gvec{b}{n}(k),
    \qquad
    \fvec{ib}{b}(k) = \Cmat{n}{b}(k)\,\fvec{ib}{n}(k)
    $$

=== "Code"

    ```python
    --8<-- "ins_sim/trajectory/kinematics.py:truth_specific_force"
    ```

**5. Angular rate.** The body's rotation over each step is taken from the
two attitudes at either end of it, exactly, as a rotation vector:

=== "Equation"

    $$
    \wvec{nb}{b}(k) = \frac{1}{\tau_i}\operatorname{rotvec}\left(\Cmat{n}{b}(k)\,\Cmat{b}{n}(k+1)\right),
    \qquad
    \wvec{ib}{b}(k) = \wvec{nb}{b}(k) + \Cmat{n}{b}(k)\,\wvec{in}{n}(k)
    $$

=== "Code"

    ```python
    --8<-- "ins_sim/trajectory/kinematics.py:truth_angular_rate"
    ```

The navigator undoes each of these steps exactly: its attitude update
applies the same rotation vector, its velocity update the same difference,
and its position update the same Euler step. The last sample, which has no
next sample to difference against, repeats the previous outputs.

!!! note "Compared with Groves (2013)"
    The specific force and angular rate are the kinematic definitions of
    Groves' navigation equations[^groves], solved for the sensor outputs.
    What is specific to ins_sim is that they are discretized to invert the
    navigator's own first-order update, so the truth and the navigator
    agree exactly when the sensors are perfect.

### In wander axes { #in-wander-axes }

The steps above need North, which a pole doesn't have.
[`TruthTrajectory.from_wander_profile`][ins_sim.trajectory.kinematics.TruthTrajectory.from_wander_profile]
takes the same steps in a [wander-azimuth frame](notation.md#frames)
instead, from a velocity profile in its axes. The frame w takes the place
of n: the heading is measured from its x axis, and the position is held as
the matrix \(\Cmat{e}{w}\), not as a latitude and longitude. The outputs are
then the exact inverse of the basic update with `nav_frame="wander"`.

- **At a pole,** a level flight straight across at 250 kt feels 1 g to
  within 0.03%, and turns no faster than the Earth and transport rates.
- **Away from the poles,** the packaged mission's velocity flown in both
  frames gives positions within 0.2 m of each other at \(\tau_i\) = 0.1 s,
  the difference between two first-order integrations. With an
  [integrating IMU](#integrating-imu), at ten profile samples per 1 s
  interval, it is 0.1 mm.
- **The bank** differs by up to 0.011° on that mission. It follows the turn
  relative to w, so it leaves out the slow spin of the NED axes. A rhumb
  line does turn, very slightly.

A mission is flown in these axes with
[`build_trajectory(..., nav_frame="wander")`][ins_sim.trajectory.kinematics.build_trajectory];
see [Missions in wander axes](#missions-in-wander-axes).

### Waypoint legs { #waypoint-legs }

A waypoint phase turns onto a leg and then flies it at a constant heading
\(\psi_{nb}\). The truth integrates that motion through the local radii of
curvature (step 3 above), so a distance \(ds\) flown along the leg moves
the position by

$$
dL_b = \frac{\cos\psi_{nb}}{R_N + h_b}\,ds,
\qquad
d\lambda_b = \frac{\sin\psi_{nb}}{(R_E + h_b)\cos L_b}\,ds .
$$

A path of constant heading is a **rhumb line** (a loxodrome). It crosses
every meridian at the same angle; it is not the great circle, which is
shorter, and on long legs the two part by about 11 km over 1,000 km. To end
a leg on its waypoint, the builder needs the heading and length of the
rhumb line from the leg's start to the waypoint, on the WGS-84 ellipsoid.

**Heading.** Dividing the two equations gives
\(d\lambda_b = \tan\psi_{nb}\,dq\), where on the ellipsoid surface
(\(h_b = 0\)) \(q\) is the *isometric latitude*[^bennett]:

$$
dq = \frac{R_N}{R_E\cos L_b}\,dL_b,
\qquad
q(L_b) = \operatorname{artanh}(\sin L_b) - e\,\operatorname{artanh}(e\sin L_b).
$$

Longitude grows linearly with \(q\) along a rhumb line, so its heading is

$$
\psi_{nb} = \operatorname{atan2}\left(\Delta\lambda_b,\, \Delta q\right),
$$

with \(\Delta\lambda_b\) wrapped to \((-\pi, \pi]\) so the leg goes the
shorter way round. A leg flown at height \(h_b\) has
\(dq\) scaled by \((1 + h_b/R_N)/(1 + h_b/R_E)\). The factor changes very
little along a leg, so it is taken at the mid-latitude. Leaving it out
would put a leg at 15,000 ft about 0.5 m short in longitude per 120 km.

**Length.** The northward part of the leg is the meridian arc between
the two latitudes, at height \(h_b\):

$$
\Delta M = M(L_{b,2}) - M(L_{b,1}) + h_b\,\Delta L_b,
\qquad
s = \frac{\Delta M}{\cos\psi_{nb}} ,
$$

where \(M(L_b)\), the distance along the meridian from the equator, is
Helmert's series in the third flattening \(n = f/(2 - f)\)[^karney]:

$$
M(L_b) = \frac{R_0}{1 + n}\Bigl[\bigl(1 + \tfrac{n^2}{4} + \tfrac{n^4}{64}\bigr)L_b
- \tfrac{3}{2}\bigl(n - \tfrac{n^3}{8}\bigr)\sin 2L_b
+ \tfrac{15}{16}\bigl(n^2 - \tfrac{n^4}{4}\bigr)\sin 4L_b
- \tfrac{35}{48}n^3\sin 6L_b
+ \tfrac{315}{512}n^4\sin 8L_b\Bigr],
$$

accurate to well under a millimetre. For a leg along a parallel,
\(\cos\psi_{nb} = 0\) and the length is
\(s = (R_E + h_b)\cos L_b\,|\Delta\lambda_b|\) instead. The code covers
both cases with one formula, \(s = \sqrt{\Delta M^2 + (k\,\Delta\lambda_b)^2}\),
where \(k = \Delta M/\Delta q\). Within \(10^{-6}\) rad of a parallel, those
two differences would lose most of their digits to cancellation, so
\(k\) is taken as its limit there, \((R_E + h_b)\cos L_b\) at the
mid-latitude.

A leg that climbs or descends changes \(h_b\) steadily along its length.
The formulas then take the mean of the start and end heights, which is
exact to first order because \(h_b\) changes linearly along the leg.

=== "Equation"

    $$
    \psi_{nb} = \operatorname{atan2}\left(\Delta\lambda_b,\, \Delta q\right),
    \qquad
    s = \sqrt{\Delta M^2 + (k\,\Delta\lambda_b)^2},
    \quad
    k = \frac{\Delta M}{\Delta q}
    $$

=== "Code"

    ```python
    --8<-- "ins_sim/trajectory/kinematics.py:rhumb_line"
    ```

**Aiming from the end of the turn.** The leg starts where the turn onto it
ends, and that point depends on the heading the turn turns to. The builder
therefore tracks where the truth is, \((L_b, \lambda_b, h_b)\), with the
same forward-Euler step as step 3. It then repeats three steps:

1. Turn toward the current heading estimate \(\psi_j\).
2. Find where the turn ends, by integrating its velocity.
3. Take the rhumb-line heading \(\psi_{j+1}\) and length from there to
   the waypoint.

The first estimate is the rhumb line from the start of the turn. It also
fixes which way the aircraft turns, the shorter way round. After that the
builder refines the turn's angle, not the heading itself, so the angle can
go past 180° when it needs to. Choosing the shorter way again on each pass
would flip a turn of nearly 180° from one side to the other. Moving the
turn's end by a heading change \(\delta\psi\) shifts the end point by about
\(R\,\delta\psi\) for a turn of radius \(R\). Seen from a waypoint \(s\)
away, that turns the bearing by at most \(R\,\delta\psi / s\). So each
pass shrinks the heading error by a factor of about \(R/s\), which is small
once the waypoint is a few turn radii away. The builder stops when the
heading changes by less than \(10^{-4}\)°, or after 20 passes.

=== "Equation"

    $$
    \psi_{j+1} = \psi_\text{rhumb}\bigl(P_\text{exit}(\psi_j) \to P_\text{fix}\bigr),
    \qquad
    \left|\psi_{j+1} - \psi_j\right| \lesssim \frac{R}{s}\left|\psi_j - \psi_{j-1}\right|
    $$

=== "Code"

    ```python
    --8<-- "ins_sim/trajectory/kinematics.py:leg_aim"
    ```

Either way, the leg is flown on the rhumb line from where the turn
actually ended, so it still ends on the waypoint. Only a waypoint within
about one turn radius, which has no exactly consistent heading, leaves a
step between the turn's heading and the leg's. The velocity smoothing
turns that step into a short roll.

**Ending on a whole step.** A phase lasts a whole number of steps, but
its natural duration rarely is one. Each turn, leg and climb therefore
rounds its number of steps \(n\) to the nearest whole number, and scales
its rate to fit: a leg of length \(s\) at speed \(v\) takes
\(n = \operatorname{round}(s / v\tau_i)\) steps at speed
\(v' = s / n\tau_i\). A climb or descent scales its
speed the same way, so that it ends on its altitude. A turn scales its
rate, so that it ends on its heading, and an orbit so that its last circle closes. The change is at most
\(1/(2n)\) of the rate: under 0.1% for a typical leg at 0.1 s.

=== "Equation"

    $$
    n = \operatorname{round}\!\left(\frac{s}{v\,\tau_i}\right),
    \qquad
    v' = \frac{s}{n\,\tau_i}
    $$

=== "Code"

    ```python
    --8<-- "ins_sim/trajectory/kinematics.py:whole_steps_straight"
    ```

Where two phases meet, they share a sample. The truth's position step from
that sample uses the sample's velocity (step 3), so the shared sample takes
the velocity of the phase that follows. Otherwise the step after a climb
would climb once more, and every altitude after it would be one step's
climb too high.

=== "Code"

    ```python
    --8<-- "ins_sim/trajectory/kinematics.py:join_segments"
    ```

**Levelling off at a waypoint.** If the aircraft descends right up to
the fix, smoothing carries some of the descent past it. The training
flight used to pass its second waypoint nearly 4 m high. The builder
reserves two smoothing widths (4 s) on either side of a fix. A turn
counts towards the level time. If the start of a pattern or approach
would draw the fix more than 1 m off altitude, the builder delays the
slope on the same track by up to 4 s, within the angle limit. The
approach still reaches the final approach fix on the glide path. After an
explicit `climb` the next slope waits three widths (6 s) for the climb's
transition to settle.

The height change divided by the time left gives the vertical speed.
The builder checks the angle and the peak acceleration of the leg's
own changes in vertical speed. A step \(\Delta v_D\) produces a Gaussian
pulse with peak \(|\Delta v_D| / (\sigma\sqrt{2\pi})\). The limit is
half of gravity. The preceding climb's pulse belongs to that climb,
however long the following leg is.

The checks use seconds before rounding the flight time to whole steps.
When rounding down would break a limit, the leg takes the next whole
step. A step spanning the start or end of the slope uses its mean
vertical speed. If the change cannot fit and is at most 1 m, the leg
stays level. The builder checks the smoothed altitude on first arrival,
before any pattern, and reports a miss over 1 m at the waypoint's
altitude line.

**What is left.** The Gaussian tails still round the level-off slightly.
On the training flight the remaining height error is under 0.1 m at
both 0.1 s and 1 s steps. At a turn the track still cuts inside by a few
metres.

On the packaged mission, at 0.1 s or 1 s, the truth passes within 6 m
of every waypoint, at its altitude to within a millimetre. The
rhumb-line formulas match GeographicLib's rhumb-line solution to under a
millimetre.

### Great-circle legs { #great-circle-legs }

With `path: great_circle` a leg follows the shortest way instead, a
**geodesic** of the ellipsoid. Along a geodesic the aircraft never turns
about its vertical. That is also how the [wander-azimuth
frame](notation.md#frames) moves, so a geodesic keeps a constant direction in
that frame, and only its heading from North changes.

**Finding the leg.** The builder needs the heading at the start and the
length. It starts from the great circle on a sphere, and then corrects it:

1. Carry \(\Cmat{e}{w}\) along the path over the ellipsoid, at the leg's mean
   height, with steps of at most 0.01 rad (64 km) of a fourth-order
   Runge–Kutta integration.
2. Resolve the waypoint's vertical in the axes at the path's end. Its
   horizontal components say how far ahead, \(x\), and to the right, \(y\),
   the waypoint is, as angles.
3. Lengthen the path by \(x\) and turn its start by \(y/\sin\sigma\), where
   \(\sigma\) is the angle between the two points. Repeat until both are
   below \(10^{-12}\) rad.

Nothing divides by \(\cos L_b\), so this works across a pole too. Against
GeographicLib, an implementation of Karney's geodesic
algorithms[^karney2013], the length of 611 legs of up to 179° agreed within
2 mm. Beyond 179° the points are almost opposite each other, the shortest way
may not be unique, and the leg is refused.

=== "Code"

    ```python
    --8<-- "ins_sim/trajectory/great_circle.py:great_circle"
    ```

**Flying it.** The builder finds the geodesic's points at every sample, and
gives each step the North and East velocity that takes the truth from one
point to the next. The leg ends on its waypoint, and the next phase goes on
at the heading the leg ends with.

=== "Code"

    ```python
    --8<-- "ins_sim/trajectory/kinematics.py:along_great_circle"
    ```

Close to a pole the heading of a straight leg turns fast, although the
aircraft doesn't. The truth's bank follows the heading, so it would be
wrong: about 1° at 250 kt when the heading turns at 0.1 °/s. A leg whose
heading turns faster than that is refused in NED.

### Missions in wander axes { #missions-in-wander-axes }

With `nav_frame="wander"` every phase is laid out in the
[wander-azimuth frame](notation.md#frames) instead of NED, so that it keeps
its shape near and over a pole. The axes start as North, East and Down at the
start point. The phases are the same, with three differences:

- **A straight segment is a geodesic,** not a rhumb line. A great-circle leg,
  a pattern's sides and a landing's centreline are then flown at a constant
  direction, with no limit near a pole.
- **A true course is turned into the axes** where it applies: a pattern's at
  its fix, a runway's at its threshold. The axes are carried to that point
  along the geodesic from the aircraft, and the course is compared with them
  there as a direction in ECEF, so no wander angle is needed at a pole.
- **A rhumb-line leg is the one that bends.** The meridians converge, so to
  keep its heading from North the leg turns in these axes, at

    $$
    \dot\psi = -\dot\lambda_b \sin L_b
              = -\frac{v_E \tan L_b}{R_E + h_b}
    $$

    Each step takes the direction halfway through it. Where that turn is
    tighter than the leg's bank angle allows, close to a pole, the leg is
    refused.

=== "Code"

    ```python
    --8<-- "ins_sim/trajectory/kinematics.py:along_rhumb_line"
    ```

An orbit, racetrack, figure-eight and raster at 89.9° N, and at either pole,
are within 0.1 m of the same patterns at 18° N. In NED they aren't quite the
same shape anywhere but at the equator, because the axes turn under the
aircraft. A racetrack at 220 kt differs from its wander twin by about 4 m at
20° latitude and 19 m at 65°.

### Patterns { #patterns }

A pattern starts at its waypoint, at the leg's altitude and speed, and
is built from the same turns and straights as a leg, on whole steps.

![Four tracks seen from above: an orbit, a racetrack with its join, a figure-eight with its join, and a raster with bulb turns, each with its waypoint marked](../assets/theory/patterns.png)

*The four patterns as flown, at 180 kt and 25° of bank. The aircraft
reaches each fix from the south-west, so all but the orbit start with a
join, in grey.*

An **orbit** is whole circles from the fix on the course flown in. Its
turn rate is scaled so the last circle closes on a sample, back on the
fix.

A **racetrack** has its inbound leg end at the fix, on the inbound
course \(\chi\). Its turns, of radius \(R\), go to the side \(s\) (+1
for right, −1 for left), so the outbound leg runs a distance \(2R\) to
that side of the inbound one. Each lap is a half circle at the fix, the
outbound leg of length \(\ell\) from abeam the fix, a half circle, and
the inbound leg. The inbound leg is flown on the rhumb line from where
the turn ended, as a waypoint leg is, so each lap ends on the fix
however the turns rounded.

When the aircraft reaches the fix on a course other than \(\chi\), the
first half circle can't put it on the outbound leg. The first lap
starts instead with a join: the shortest path from the fix, on the
course flown in, to the point abeam the fix on the outbound heading
\(\chi + 180°\), made of turns of radius \(R\) and straights. That is a
Dubins path[^dubins]: three segments, turn-straight-turn or
turn-turn-turn, any of which may have zero length. The builder tries all
six kinds with the closed-form lengths of Shkel and Lumelsky[^shkel] and
flies the shortest. On the inbound course, the join is the half circle.

=== "Equation"

    $$
    P_\text{abeam} = P_\text{fix} + 2Rs
    \begin{bmatrix} -\sin\chi \\ \cos\chi \end{bmatrix},
    \qquad
    \psi_\text{abeam} = \chi + 180°
    $$

=== "Code"

    ```python
    --8<-- "ins_sim/trajectory/kinematics.py:racetrack_lap"
    ```

The velocity smoothing cuts inside each turn at the fix by a few metres,
as it does after a waypoint leg: on the racetracks of the tests, at 25°
and 30° of bank, the truth passes within 6 m of the fix on every lap.

A **figure-eight** is two circles of radius \(R\) that touch at the fix,
one on each side of the axis \(\chi\), their common tangent there. Each
loop goes through the fix on the heading \(\chi\), around a full circle
to the side \(s\), back through the fix on \(\chi\), and around the
other circle the other way. A full circle closes on itself as the truth
steps it: the velocity turns through the whole circle in equal steps,
so its sum over the circle is zero.

When the aircraft reaches the fix on another course, a join comes
first. A Dubins path back to the fix itself would not do: stepped
forward one sample at a time, a turning path ends up to a step's travel
(about 100 m at \(\tau_i\) = 1 s) from where it was drawn, and a Dubins
path to its own starting point changes shape abruptly as its end moves.
The join instead flies the Dubins path to a point \(2R\) short of the
fix on the axis, then the rhumb line from where the truth is to the
fix, as a waypoint leg does, so the loops start on the fix.

=== "Code"

    ```python
    --8<-- "ins_sim/trajectory/kinematics.py:figure_eight"
    ```

At the fix the turn reverses, from one circle to the other. Just before
the crossing the path curves around one circle and just after around
the other, mirror images about the axis, so the velocity smoothing
rounds the roll reversal without moving the crossing sideways. On the figure-eights of the tests, at 25°
of bank, the truth crosses the fix within 5 m on every loop at 0.1 s, and
within 7 m at 1 s.

A **raster** is a survey of parallel lines, a spacing \(d\) apart. The
first starts at the fix on the track \(\chi\), and each line after it is
flown the other way, \(d\) to the side \(s\) of the last. The turn onto
a line is two halves with a straight across between them, flown square
to the track. A half turns away from the next line by \(\alpha\), then
toward it by \(90^\circ + \alpha\), on circles that touch, and the
second half mirrors the first. With a straight across of length
\(\ell\), the lines are

=== "Equation"

    $$
    d = 2R\,(2\cos\alpha - 1) + \ell
    $$

apart. When \(d \ge 2R\) (plus a margin of two steps' travel),
\(\alpha = 0\): a U-turn of two quarter circles and a straight. When
the lines are closer it is a bulb turn, with \(\alpha\) set for a
straight across of that margin; it swings out \(2R(1 - \cos\alpha)\)
beyond the line before turning onto the next.

The turns end on whole steps, which changes their radii a little, and
the truth steps them forward (step 3), so the second half does not add
exactly what was drawn. The straight across is therefore measured from
where the truth is: its distance across the track from the fix, less
what the second half adds, found by flying it ahead on a copy. Each line
is flown on the track's heading or its reverse, which the truth flies
as a rhumb line, and its length is measured from the truth along the
track, so every line ends abeam the fix or at its full length. The
stepped turn leaves the next line starting up to a step's travel beyond
(about 110 m at \(\tau_i\) = 1 s), so each line covers the whole length.
On the rasters of the tests, with U-turns and bulb turns, the lines are
parallel and land on their spacing within 1 m at 0.1 s and 1 s.

=== "Code"

    ```python
    --8<-- "ins_sim/trajectory/kinematics.py:raster"
    ```

**Changing altitude and speed.** A pattern with an `exit` is flown with
segments that change both: the speed steadily in time, from \(v_a\) to
\(v_b\), and the altitude in step with the distance flown, so the
flight-path angle \(\gamma\) holds through the segment. A segment of
horizontal length \(s\) takes \(n\) whole steps. The truth steps each
sample's velocity forward (step 3), so the length it flies is a sum, not
an integral. A small bump in speed, zero at both ends, makes the sum the
length exactly, so each segment ends on its length, its altitude and both
its speeds.

=== "Equation"

    $$
    v_{h,k} = \Bigl(v_a + (v_b - v_a)\frac{k}{n}\Bigr)\cos\gamma + c\,k\,(n - k),
    \qquad
    \tau_i \sum_{k=0}^{n-1} v_{h,k} = s
    $$

A racetrack, a figure-eight or a raster is laid out once at its entry speed to
measure it; spread over it, the change then follows the distance flown,
and the last leg ends on the exit values. On its last leg, the change is
flown on that leg alone. A racetrack's inbound legs are aimed at the
fix as before, so every lap still ends on it; a figure-eight's circles
that change speed end up to about 10 m from the fix at 1 s, and a
raster's lines are measured from the truth as before. An orbit is not aimed: one that
changes speed ends within about 15 m of its fix at \(\tau_i\) = 1 s,
and the next leg is aimed from wherever it ends.

### Landing approach { #landing-approach }

A landing flies a straight-in approach. The extended centreline is the
rhumb line through the threshold on the runway's true heading \(\psi_r\),
the line the truth flies at that heading. The final approach fix (FAF)
is on it, a distance \(L\) (`final_length_nm`) out. The glide path
crosses the threshold at the threshold crossing height \(h_{TCH}\) and
rises at the glide path angle \(\gamma_{GP}\), so at a distance \(x\)
out its height above mean sea level is

=== "Equation"

    $$
    h_{GP}(x) = h_{thr} + h_{TCH} + x\tan\gamma_{GP}
    $$

where \(h_{thr}\) is the threshold's elevation.

The aircraft joins the centreline by the shortest path of turns and a
straight, as a racetrack's join is, at a distance \(\ell\) beyond the
FAF, and flies the centreline to the FAF. \(\ell\) is two turn radii,
so it rolls out well before the fix, or none when it is already on the
centreline, on its heading, before the FAF. The speed and altitude
change steadily over the way to the FAF, as a pattern's `exit` does, to
reach the approach speed and \(h_{GP}(L)\) there. If that climb or descent
over the path's length is steeper than the `defaults` limit, \(\ell\)
grows until it fits; the path only lengthens as \(\ell\) grows, and once
the join is behind the aircraft the path gains a circle. From the FAF
the aircraft descends at \(\gamma_{GP}\), at the approach speed, on the
rhumb line over the threshold to where the [flare](#flare) starts.

The join is aimed in the flat frame of the phases and the truth does
not end exactly there, so the join is moved across the centreline by
where the truth ended, and flown again. A turn onto the centreline of
under half a step is flown in one step, at a gentler rate, rather than
left out: a heading off by a few hundredths of a degree would carry the
aircraft metres off the centreline by the threshold. On the approaches
of the tests, from five starts at 0.1 s and 1 s, the truth holds
the centreline within 10 m from 10 s after it rolls out, follows the
glide path within 0.05°, and crosses the threshold within 1 m.

=== "Code"

    ```python
    --8<-- "ins_sim/trajectory/kinematics.py:approach"
    ```

### Flare { #flare }

![Height above the runway against distance from the threshold, for the flown landing and the glide path extended to the aim point](../assets/theory/landing_profile.png)

*The end of a landing with the default values, flown at 140 kt to a
touchdown at 125 kt. Heights are drawn about 7 times larger than
distances.*

The glide path meets the runway \(x_{GP} = h_{TCH}/\tan\gamma_{GP}\) past
the threshold. The flare leaves it at \(x_f\), a height \(h_f\) above the
runway, on a curve whose slope changes steadily with the distance
\(s\) flown, from \(-\tan\gamma_{GP}\) to \(-\tan\gamma_{td}\), the slope of
sinking at 2 ft/s at the touchdown speed. Over its length \(\ell_f\) the
height above the runway is

=== "Equation"

    $$
    h(s) = h_f - s\tan\gamma_{GP}
           + \frac{s^2}{2\ell_f}\left(\tan\gamma_{GP} - \tan\gamma_{td}\right),
    \qquad 0 \le s \le \ell_f
    $$

so it drops \(h_f = \tfrac{1}{2}\ell_f(\tan\gamma_{GP} + \tan\gamma_{td})\)
and touches down at \(x_{td} = x_f + \ell_f\), `distance_m` past the
threshold. Starting on the glide path, \(h_f = (x_{GP} - x_f)\tan\gamma_{GP}\),
which gives

=== "Equation"

    $$
    \ell_f = \frac{2\tan\gamma_{GP}}{\tan\gamma_{GP} - \tan\gamma_{td}}
             \left(x_{td} - x_{GP}\right)
    $$

A flare out of the glide path therefore always lands beyond \(x_{GP}\),
and the closer, the shorter and harder it is: at the approach speed
\(v\) it pulls up by about
\(v^2(\tan\gamma_{GP} - \tan\gamma_{td})/\ell_f\). With the defaults, 3°
and 50 ft, \(x_{GP}\) is 291 m; a touchdown at 400 m flares from 8 m
(27 ft), 133 m past the threshold, at 0.085 g. Checking the mission
keeps it under 0.15 g and starting past the threshold.

The speed falls steadily, step by step, from the approach speed to the
touchdown speed, over the whole number of steps nearest \(\ell_f\). The
flare is the length those steps fly, so it starts where that length
before the touchdown point is, on the glide path, and its slope at
touchdown is the one that brings it down to the runway there: a sink of
2 ft/s at 0.1 s, about 2.3 ft/s at 1 s. When a step is so coarse that this would start
the flare before the threshold, or end it rising, the flare keeps its own
length instead, and its speeds are trimmed to fly it on those steps. The approach's glide path runs on
past the threshold to the flare, in one straight from the FAF.

The truth's velocity smoothing stops where the flare starts. Smoothing
a curve lifts it, by about \(a\sigma^2/2\) for a vertical acceleration
\(a\): more than a metre here. It would also blur the touchdown over
several seconds. Before the flare the velocity is steady on the glide
path, so the smoothed part meets the flare without a step. Pitch then
follows the flight path smoothly from −3° to about −0.5° at touchdown,
at under 1°/s.

**No angle of attack.** As everywhere in the truth, the nose points along
the velocity. A real aircraft holds its nose several degrees above its path
to make lift at approach speed, and raises it further in the flare as it
slows. The truth instead crosses the threshold 3° nose down and touches
down half a degree nose down. For the simulation this means:

- **The path is realistic, the attitude is not.** The position, velocity
  and sink rate are those of a normal flare, but don't read the truth's
  pitch as the aircraft's deck angle.
- **The IMU outputs are those of an IMU mounted along the path.** A real
  IMU, fixed to the airframe, would be tilted by the angle of attack, so
  gravity would divide differently between its x and z accelerometers. The
  specific force in North, East and Down is the same.
- **The navigation errors barely change.** An error in a sensor would act
  along an axis tilted by a few degrees, for the few minutes of the
  approach. The [landing assessment](monte-carlo.md#landing-success) looks
  only at the position, before the flare starts, so the flare's attitude
  doesn't enter it.

=== "Code"

    ```python
    --8<-- "ins_sim/trajectory/kinematics.py:flare"
    ```

### On the runway { #on-the-runway }

The flare touches down sinking at about 2 ft/s, and the runway stops
that sink in one step: the touchdown jolt. On the runway the aircraft
holds the runway heading and stays level.

**The jolt and the time step.** The truth steps each sample's velocity
forward over one interval \(\tau_i\), and the IMU outputs are the change
in velocity over each interval divided by \(\tau_i\). The last step of
the flare comes down at the flare's mean sink over that step, and the
next sample is on the runway, sinking no more. The slope of the flare
changes steadily with distance, so that mean sink is the sink at
touchdown, \(v_s\), plus half of what the flare's vertical acceleration
\(a_f\) adds over a step. The whole of it stops within one interval, so
the vertical specific force at touchdown rises above gravity by

=== "Equation"

    $$
    \Delta f_D \approx \frac{v_s}{\tau_i} + \frac{a_f}{2},
    \qquad
    a_f = \frac{v_h^2\left(\tan\gamma_{GP} - \tan\gamma_{td}\right)}{\ell_f}
    $$

where \(v_h\) is the horizontal speed at touchdown. Pitch follows the
velocity's direction, so it steps by the angle of that last sink,
\(\arctan\!\big((v_s + a_f\tau_i/2)/v_h\big)\), within one interval:

=== "Equation"

    $$
    q \approx \frac{v_s}{v_h\,\tau_i} + \frac{a_f}{2\,v_h}
    $$

The first term of each grows as the step shrinks; the second is the
flare's own curvature and doesn't depend on it. What doesn't change with
\(\tau_i\) is the change of velocity itself, \(\int \Delta f_D\,dt \approx v_s\):
the step only sets how short a time it is spread over. With the
defaults, \(v_s\) = 0.60 m/s and \(a_f\) = 0.07 g at 0.1 s:

| \(\tau_i\) | Sink at touchdown | Jolt \(\Delta f_D\) | Pitch step | Pitch rate \(q\) |
| ---------- | ----------------- | ------------------- | ---------- | ---------------- |
| 0.1 s | 2.0 ft/s | 0.65 g | 0.57° | 5.7°/s |
| 1 s | 2.3 ft/s | 0.10 g | 0.91° | 0.9°/s |

At 1 s the sink at touchdown is a little higher, because the flare is
fitted to whole steps (see [Flare](#flare)), and the pitch step is
larger because the last step's mean sink is farther from it. A real
landing gear spreads the same change of velocity over a few tenths of
a second, so at steps that short the truth's jolt is about the size an
accelerometer would feel; at coarser steps it is spread thinner.

- **`stop`** slows at `rollout_decel_mps2`, \(a\), from the touchdown
  speed \(v_{td}\) to rest, trimmed to stop on a whole step. The truth
  steps each speed forward, so it stops
  \(v_{td}^2/(2a) + v_{td}\tau_i/2\) past the touchdown point, about
  1,040 m at 125 kt and 2 m/s². At rest the heading is held, as it is
  below `V_HOLD_HEADING` anywhere. When a `ground_roll` follows, it
  waits \(4\sigma\), about 8 s, at rest first, and rolls again from
  where it stopped, on the runway heading.
- **`touch_and_go`** rolls on at the touchdown speed for \(4\sigma\),
  about 8 s, before its `takeoff`.
- **`end`** ends the mission at touchdown.

The smoothing resumes on the runway: after the stop, at rest, or at
touchdown for a touch and go. The wait, or the roll, is longer than the
smoothing reaches, so smoothing the next ground roll or takeoff doesn't
reach back into the landing. It still starts the next phase gently, as
it rolls into every turn: within the 8 s the aircraft starts to creep
from rest, or to lift off the runway.

=== "Code"

    ```python
    --8<-- "ins_sim/trajectory/kinematics.py:rollout"
    ```

### Integrating IMU { #integrating-imu }

The default outputs describe a vehicle that moves in jumps, one step at a
time. To test how well the navigator integrates continuous motion, ins_sim
can instead give the outputs of a real IMU, which integrates the rates over
each interval. With `oversample` set to \(M\), the mission is built at the
finer step \(\tau_f = \tau_i/M\), and the truth is the continuous motion
through those fine samples: between two of them the body turns relative to
NED at a constant rate, the velocity changes at a constant rate, and the
specific force in NED is constant, with gravity and the Coriolis term at
the mean of their values at the two samples. The states are kept every \(M\)-th
sample, and the outputs are the averages of \(\wvec{ib}{b}\) and
\(\fvec{ib}{b}\) over each interval \(\tau_i\), which is what an integrating
IMU reports.

**1. Position**, by the trapezoidal rule, since the velocity changes
linearly between fine samples:

=== "Equation"

    $$
    h_{b,j+1} = h_{b,j} - \tfrac12\left(v_{D,j} + v_{D,j+1}\right)\tau_f,
    \qquad
    L_{b,j+1} = L_{b,j} + \tfrac12\left(\frac{v_{N,j}}{R_{N,j} + h_{b,j}} + \frac{v_{N,j+1}}{R_{N,j+1} + h_{b,j+1}}\right)\tau_f
    $$

    and likewise for \(\lambda_b\). The radii at the end of the step are
    taken at a latitude predicted with the start values, which keeps the
    update second order.

=== "Code"

    ```python
    --8<-- "ins_sim/trajectory/kinematics.py:fine_position"
    ```

**2. Integrated outputs.** Over the fine step \(j\) the body turns through
\(\boldsymbol{\phi}_j = \operatorname{rotvec}(\Cmat{n}{b}(j)\,\Cmat{b}{n}(j+1))\)
relative to NED, so the NED-to-body matrix is
\(\exp(-s\skew{\boldsymbol{\phi}_j})\Cmat{n}{b}(j)\) a fraction \(s\) of
the way through it. Averaging that over the step gives the matrix
\(\boldsymbol{\Gamma}(-\boldsymbol{\phi}_j)\Cmat{n}{b}(j)\), with
\(\boldsymbol{\Gamma}(\mathbf{x}) = \Ithree + \frac{1 - \cos x}{x^2}\skew{\mathbf{x}} +
\frac{x - \sin x}{x^3}\skew{\mathbf{x}}^2\) and \(x = |\mathbf{x}|\):

=== "Equation"

    $$
    \avec{ib,j}{b} = \boldsymbol{\phi}_j + \tau_f\,\boldsymbol{\Gamma}(-\boldsymbol{\phi}_j)\,\Cmat{n}{b}(j)\,\bar{\boldsymbol{\omega}}_{in}^n(j),
    \qquad
    \uvec{ib,j}{b} = \tau_f\,\boldsymbol{\Gamma}(-\boldsymbol{\phi}_j)\,\Cmat{n}{b}(j)\,\fvec{ib}{n}(j)
    $$

    with \(\fvec{ib}{n}(j)\) as in step 4 above, at the fine step, but with
    gravity and the Coriolis term averaged over the two samples, and
    \(\bar{\boldsymbol{\omega}}_{in}^n(j)\) the mean of \(\wvec{in}{n}\) at
    the two samples. The outputs are the sums over the \(M\) fine steps of each interval,
    divided by \(\tau_i\).

=== "Code"

    ```python
    --8<-- "ins_sim/trajectory/kinematics.py:integrated_imu"
    ```

The truth is still built from fine samples, so it is continuous motion only
to the extent that the fine step resolves it. Against it, a navigator at
\(\tau_i\) shows its own error plus a floor from the fine step that falls
as \(\tau_f\) shrinks: on the packaged mission, about 2 m of horizontal
error at \(\tau_f\) = 0.01 s, and 0.6 m at 0.005 s. Keep \(M\) large enough that the
floor stays below the error you want to see. The
[Strapdown mechanization](mechanization.md#precision-mechanization) page
describes the navigator that integrates these outputs accurately.

## What it looks like

![The ideal gyro and accelerometer outputs, in body axes, along the packaged mission](../assets/theory/truth_imu.png)

What a perfect IMU measures along the packaged mission, at the app's default
\(\tau_i\) = 0.1 s. Every feature has a simple physical reading:

- **Accelerometer z**: −9.8 m/s² in level flight, the reaction to gravity.
  It reaches −11.3 m/s² in the 30° banks of the two orbits,
  \(g/\cos 30°\), and −10.8 m/s² in the 25° turns to the waypoints. In the
  10° climb it is \(-g\cos 10°\) = −9.6 m/s².
- **Accelerometer x**: the takeoff run, then +1.7 m/s² during the climb,
  where the pitched-up accelerometer feels \(g\sin 10°\) of gravity. Later
  come the two speed changes.
- **Accelerometer y** stays close to zero throughout, because every turn is
  coordinated.
- **Gyros**: in a banked turn the turn rate splits between the body's z axis
  (\(\dot\psi_{nb}\cos\phi_{nb}\)) and its y axis
  (\(\dot\psi_{nb}\sin\phi_{nb}\)). The x gyro shows the brief roll into and
  out of each turn.

Earth rate, 15 °/h or 0.004 °/s, is in the gyro outputs too, but far too
small to see at this scale.

The [zero-noise round trip](../validation/index.md#zero-noise-round-trip)
on the Validation page feeds these outputs back through the navigator, which
reproduces the truth to \(2.4 \times 10^{-8}\) m. The
[Strapdown mechanization](mechanization.md#what-it-looks-like) page plots
that residual.

## Assumptions & limitations

!!! warning "Assumptions & limitations"
    - **Point-mass flight.** The body axes follow the velocity: no angle of
      attack, no sideslip, no wind, no vibration, and no lever arm between
      the IMU and the vehicle's reference point.
    - **No integration error to find, by default.** The default outputs are
      piecewise constant over each step and invert the navigator's own
      basic discretization. The navigator's integration errors, such as
      coning, sculling and its first-order velocity update, are therefore
      invisible: the simulator behaves as if the navigation algorithm were
      perfect. An [oversampled truth](#integrating-imu) makes them visible.
    - **The sample interval shows up in turns.** The specific force is the
      forward difference across a step, so during a turn it has a small
      component along the direction of flight, about
      \(-v_h\dot\psi_{nb}^2\tau_i/2\). At \(\tau_i\) = 1 s that is about
      −0.1 m/s² in the orbits, as the example below prints; at 0.1 s it is
      ten times smaller. The navigator undoes it exactly.
    - **Legs are rhumb lines by default.** A waypoint leg keeps a constant
      heading from the end of its turn to the fix, so it follows the WGS-84
      rhumb line, not the shorter
      [great circle](#great-circle-legs), unless asked to. See
      [Waypoint legs](#waypoint-legs).
    - **Landings are idealized.** The flare has no angle of attack (see
      [Flare](#flare)), the touchdown stops the sink in one step, and the
      aircraft holds the centreline without wind or steering errors. Only
      straight-in approaches are flown, not published procedures.
    - **Not over the poles in NED.** A mission that starts at, crosses or
      comes near one needs
      [`nav_frame="wander"`](#missions-in-wander-axes). `run_monte_carlo`
      can use its truth; the covariance analysis can't yet, and refuses it.
    - **Standard atmosphere.** Mach numbers are converted to speed with the
      ISA temperature at the current altitude, up to 20 km. The departure
      altitude, given above mean sea level, is used as the ellipsoidal
      height.

## In the code

| Quantity | Equation | Implemented in |
| -------- | -------- | -------------- |
| Mission phases and smoothing | Phase table, \(G_\sigma * \vvec{eb}{n}\) | [`build_trajectory`][ins_sim.trajectory.kinematics.build_trajectory] |
| Attitude from velocity | \(\psi_{nb}\), \(\theta_{nb}\), \(\phi_{nb}\) | `_euler_from_velocity` in `ins_sim/trajectory/kinematics.py` |
| Curvilinear position | Forward-Euler \(L_b\), \(\lambda_b\), \(h_b\) | [`TruthTrajectory`][ins_sim.trajectory.kinematics.TruthTrajectory] |
| Ideal IMU outputs | \(\fvec{ib}{b}\), \(\wvec{ib}{b}\) | [`TruthTrajectory`][ins_sim.trajectory.kinematics.TruthTrajectory] |
| Integrating IMU | \(\avec{ib}{b}\), \(\uvec{ib}{b}\) over each interval | `oversample` in [`TruthTrajectory`][ins_sim.trajectory.kinematics.TruthTrajectory] and [`build_trajectory`][ins_sim.trajectory.kinematics.build_trajectory] |
| Truth in wander axes | \(\Cmat{e}{w}\), \(\vvec{eb}{w}\), \(\Cmat{b}{w}\) | [`TruthTrajectory.from_wander_profile`][ins_sim.trajectory.kinematics.TruthTrajectory.from_wander_profile] |
| Great-circle legs | Heading and length of a geodesic | [`great_circle`][ins_sim.trajectory.great_circle.great_circle] and [`follow_great_circle`][ins_sim.trajectory.great_circle.follow_great_circle] |
| Missions in wander axes | \(\dot\psi = -\dot\lambda_b \sin L_b\) on a rhumb line | `nav_frame` of [`build_trajectory`][ins_sim.trajectory.kinematics.build_trajectory]; `_WanderPosition` in `ins_sim/trajectory/kinematics.py` |
| Patterns | Orbit, racetrack, figure-eight, raster, Dubins join | `_orbit`, `_racetrack`, `_figure_eight`, `_raster`, `_Flight` and `_dubins` in `ins_sim/trajectory/kinematics.py` |
| Landings | \(h_{GP}(x)\), \(h(s)\), rollout | `_approach`, `_flare_plan`, `_flare` and the rollout in `ins_sim/trajectory/kinematics.py`; the gates are [`LandingGate`][ins_sim.trajectory.kinematics.LandingGate] |
| Smooth test paths | Cubic spline through NED waypoints, flown at constant speed | [`NEDSplinePath`][ins_sim.trajectory.spline.NEDSplinePath], [`TruthTrajectory.from_spline`][ins_sim.trajectory.kinematics.TruthTrajectory.from_spline] |

This example builds the packaged mission at \(\tau_i\) = 1 s, prints the
ideal accelerometer output in level flight and in the most steeply banked
turn, and runs the zero-noise round trip:

=== "Script"

    ```python
    --8<-- "docs/examples/truth_imu.py"
    ```

=== "Output"

    ```text
    --8<-- "docs/examples/truth_imu.txt"
    ```

In level flight the accelerometers also sense 0.008 m/s² sideways and a
little more than gravity vertically. Holding a constant velocity relative
to the rotating, curved Earth is an accelerated motion in inertial space,
and those are the Coriolis and transport terms of the specific force.

## References

[^groves]: [Groves (2013)](../reference/bibliography.md#groves2013), Chapter 2,
    for specific force and the kinematics of rotating frames, and Chapter 5
    for the navigation equations that the ideal outputs invert.
[^bennett]: [Bennett (1996)](../reference/bibliography.md#bennett1996) for
    rhumb lines on the ellipsoid and the isometric latitude.
[^dubins]: [Dubins (1957)](../reference/bibliography.md#dubins1957) for
    the shortest paths of bounded curvature between two poses.
[^shkel]: [Shkel & Lumelsky (2001)](../reference/bibliography.md#shkel2001)
    for the closed-form lengths of the six kinds of Dubins path.
[^karney]: [Karney (2011)](../reference/bibliography.md#karney2011) for the
    meridian arc as a series in the third flattening.
[^karney2013]: [Karney (2013)](../reference/bibliography.md#karney2013) for
    geodesics on the ellipsoid.
