# Simscape Multibody braking on a level plane

**All 50 runs passed after we gave the suspension time to settle and observed braking for longer. The original sweep failed all 50 runs.** In the revised straight test at 2.5 rad/s, the chassis was moving at 0.334 m/s when braking began. It travelled another 0.1204 m over the next 1.6 s. These are short, deterministic drive and brake tests on one surface. They provide no estimate of navigation success on lunar terrain.

| Test | Settings | Passed | Simulation time per run | Recorded evidence |
|---|---:|---:|---:|---|
| Initial timing | 50 | 0 | 1.8 s | [Sweep](evidence/v5/bench-early.csv) and [straight trace](evidence/v5/bench-early-step.csv) |
| Revised timing | 50 | 50 | 3.0 s | [Sweep](evidence/v5/simscape.csv) and [straight trace](evidence/v5/bench-step.csv) |
| Finer solver settings | 5 | 5 | 3.0 s | [Sweep](evidence/v5/bench-fine.csv) and [straight trace](evidence/v5/bench-fine-step.csv) |

The validation unit is a distinct input combination. The revised run repeats the original combinations. The five finer runs repeat a subset, so they contribute no additional operating points. The [separate build test](evidence/v5/check-multibody.csv) checked that the two-second model ran and all six shafts rotated.

## The physical model

The [generator](../+v5/buildMultibody.m) imports the [rover description](../ros2_ws/src/selene_ros/urdf/selene.urdf) into a [floating chassis model](../models/v5/selene5LunarBench.slx). The chassis starts 2 mm above first contact. Six disks of radius 0.14 m interact with a horizontal infinite plane under gravity of 1.62 m/s². The mass of 27.2 kg gives a static weight of 44.064 N. The contact blocks retain their R2026b defaults. These parameters have no calibration against lunar soil.

Six wheel servos use a speed error gain of 0.65 N·m per rad/s and limit torque commands to ±0.95 N·m. Four steering servos use proportional and damping gains of 8 N·m/rad and 0.35 N·m·s/rad. The two rockers receive the same restoring torque from their summed motion, with gains of 20 N·m/rad and 2 N·m·s/rad. This coupling models a compliant differential. The [reduced rover](PHYSICS5.md) instead estimates support from terrain samples at fixed horizontal offsets.

The [sweep](../benchStudy5.m) holds each wheel speed reference for 0.8 s and then requests zero speed. Ten references from 1.0 through 5.5 rad/s in 0.5 rad/s increments combine with steering requests of 0, ±0.12 and ±0.25 rad. Front and rear wheels steer in opposite directions. The steering request remains active during braking.

## Why the first timing failed

The first protocol sampled the initial drop and rebound. The preload test integrated the sum of six normal forces over the indicated interval and divided by elapsed time. The acceptable error was less than 2.5 N from the static weight. The revised test retained the limit, moved the sampling interval and drive onset later, and extended the observation after the brake command.

| Quantity | Initial timing | Revised timing |
|---|---:|---:|
| Preload interval | 0.180–0.245 s | 0.450–0.595 s |
| Mean total normal force | 48.0525 N | 44.0641 N |
| Range during preload, first trace | 9.91–131.71 N | 43.97–44.14 N |
| Drive onset | 0.25 s | 0.60 s |
| Brake request | 1.05 s | 1.40 s |
| Time remaining after request | 0.75 s | 1.60 s |
| First trace, maximum speed in last 0.15 s | 0.04923 m/s | 0.000159 m/s |

All 50 early runs missed the preload tolerance. In 28 cases the **final sample alone** exceeded the 0.025 m/s speed limit. Others could still fail the full 0.15 s test. For example, the first trace ended at 0.01788 m/s but exceeded the limit earlier in that window. The two protocols also accumulated different amounts of idle power. Comparing total watt-hours between them would mix motion and elapsed time.

The revised result is conditional on a timing change made after observing these failures. It shows that the rover can slow sufficiently with more time. It does not show that the original deadline was achievable.

## What counted as a pass

A run had to reach the requested end time within 1 ms and keep the logged wheel rates, torque commands, normal forces, planar speed, chassis position and tilt finite. The test also checked quaternion normalisation. In addition to the preload criterion, all of these conditions applied.

- Peak chassis tilt stayed below 25° and the absolute wheel torque command stayed at or below 0.9501 N·m.
- Final forward displacement exceeded 0.03 m.
- Horizontal chassis speed stayed below 0.025 m/s during the final 0.15 s.
- Every wheel had positive mean normal force over the logged samples in that final interval.

A pass allows residual motion. Positive mean load permits temporary unloading. The aggregate CSV stores the pass flag and endpoint speed. Only the first case in each sweep has a complete archived trace for independent checks of the full terminal interval.

## Speed, stopping distance and energy

The table shows straight runs from the revised sweep. Brake travel is the sum of horizontal path increments from the sample nearest the brake request to the end. Forward displacement covers the complete run. The two distance columns therefore overlap.

| Shaft request (rad/s) | Peak chassis speed (m/s) | Forward displacement (m) | Travel after brake (m) | Estimated total (Wh) |
|---:|---:|---:|---:|---:|
| 1.0 | 0.1391 | 0.1119 | 0.0253 | 0.006785 |
| 2.0 | 0.2739 | 0.2216 | 0.0828 | 0.007251 |
| 2.5 | 0.3340 | 0.2714 | 0.1204 | 0.007595 |
| 3.0 | 0.3779 | 0.3081 | 0.1526 | 0.007958 |
| 4.0 | 0.3925 | 0.3223 | 0.1662 | 0.008524 |
| 5.5 | 0.3963 | 0.3288 | 0.1728 | 0.009348 |

Across all 50 revised runs, braking travel ranged from 0.0230 to 0.1728 m. The highest end speed was 0.000152 m/s. Torque commands reached the limit in 45 cases. Increasing the straight reference from 4.0 to 5.5 rad/s produced only a 0.0037 m/s increase in peak speed during the short pulse. The reference multiplied by the wheel radius is a commanded rim speed. Chassis motion also depends on available torque, contact forces and the time allowed to accelerate.

The sweep estimates electrical energy as `(8 T + W⁺ / 0.78) / 3600` Wh. The duration T is in seconds. W⁺ integrates the positive part of commanded torque times shaft speed separately for each wheel. The torque logger sits before a 1 ms actuator input filter. This is a work estimate, with no steering power, regeneration, drive electronics dynamics or battery measurements. For the 2.5 rad/s straight trace, 2.60744 J of estimated positive drive work and 24 J of assumed electronics consumption give 0.007595 Wh after the efficiency correction.

The 50 revised runs covered 150 simulated seconds. Timed simulation calls totalled 28.77 s, with a median of 0.523 s per call and a median real-time factor of 5.74. Fast Restart was active. These host measurements include the first simulation call and exclude the script’s setup and CSV writes.

## Independent checks on the archived signals

**Impact and steady loading.** Free fall through 2 mm under 1.62 m/s² predicts contact after 49.69 ms. The first positive load in the revised straight trace appeared at 49.71 ms. A single wheel briefly reached 170.37 N at 51.75 ms, before the drive request. The largest wheel force after drive onset in that trace was 21.05 N. The full-run peak describes the initial impact and cannot serve as a sustained wheel load. The peak tilt of 0.00540° also occurred before drive onset in this trace. A level plane provides little challenge to rollover stability.

**Braking and steering.** In the first revised trace the chassis travelled 0.15101 m before the zero request and 0.120375 m thereafter. It first fell below 0.025 m/s about 0.701 s after that request. Across 20 matched left and right turns in the revised sweep, final longitudinal displacements differed by at most 0.61 μm and lateral displacements summed to within 0.033 μm of zero. This symmetry checks the steering signs. None of these runs moved more than 14.2 mm sideways, so they say little about sustained turning.

**Solver sensitivity.** The main runs used ode15s with a maximum step of 1 ms and relative tolerance 10⁻⁵. For the five steering settings at 2.5 rad/s, the rerun halved both limits. The largest absolute changes were 1.87 μm in final forward position, 1.74 μm in braking travel, 0.0041 N or less in peak wheel load and 0.00036 N or less in preload. Simultaneous changes to two settings at one speed cannot establish a convergence order. Small numerical differences give no evidence about how realistic the contact law is.

## Reproduce

From the repository root in MATLAB R2026b with Simulink, Simscape and Simscape Multibody, close the bench diagram before running the sweep. The script loads the supplied model, adds instrumentation in memory, writes the CSVs under `results/v5` and closes the model without saving the instrumented variant.

```matlab
setupSelene()
verifyV5("multibody")
early = benchStudy5(50,"early");
settled = benchStudy5(50,"settled");
fine = benchStudy5(5,"fine");
```

The following independent calculation uses Python and NumPy 2 or later from the repository root. It checks the archived sample times, six normal-force channels, six torque commands and six wheel rates against the first row of the revised sweep.

```python
from pathlib import Path
import numpy as np

root = Path("documentation/evidence/v5")
def read(name):
    return np.genfromtxt(root / name, delimiter=",", names=True)

s = read("bench-step.csv")
runs = read("simscape.csv")
assert len(runs) == 50 and runs["passed"].sum() == 50
assert len(set(zip(runs["targetRadSec"], runs["steeringRad"]))) == 50
r = runs[0]
t = s["t"]
assert np.all(np.diff(t) >= 0) and abs(t[-1] - 3.0) < 0.001
def channels(prefix):
    return np.column_stack([s[f"{prefix}_{i}"] for i in range(1, 7)])

N = channels("N")
load = N.sum(axis=1)
pre = (t > 0.45) & (t < 0.595)
late = t > 2.85
preload = np.trapezoid(load[pre], t[pre]) / np.ptp(t[pre])
work = np.trapezoid(np.maximum(channels("tau") * channels("omega"), 0).sum(axis=1), t)
brake = np.argmin(abs(t - 1.40))
path = np.hypot(np.diff(s["x"][brake:]), np.diff(s["y"][brake:])).sum()
assert np.allclose(load, s["loadN"], atol=1e-8, rtol=0)
assert np.allclose([preload, work, path], [r["preloadN"], r["positiveWorkJ"],
                   r["brakingTravelM"]], atol=1e-8, rtol=0)
assert s["v"][late].max() < 0.025 and N[late].mean(axis=0).min() > 0
```
