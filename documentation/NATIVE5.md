# Native MATLAB mission results

**v4 succeeded on 100 of 100 synthetic assignments and v5 on 96 of 100.** Both succeeded on 96 assignments. On 100 lunar windows, v5 succeeded on 42 with the light model and 42 with six contacts.

The 416 assignments comprise 200 paired synthetic runs, 200 lunar runs and 16 separate fault tests. These are native MATLAB missions. The [portable navigation campaign](NAV5.md), [standalone braking cases](PHYSICS5.md) and [robotics tests](ROS5.md) have separate denominators.

## How the simulator scores a mission

Success requires a stopped arrival within 1 m of the goal, at least 10% battery reserve and compliance with the deadline. Six-contact runs also require a positive minimum support margin and a parked final state. The simulator labels a missing initial route as no launch with zero motion ticks. An abort can be a correct protective response, but it still counts against mission completion. The unsafe label can override an earlier outcome in the six-contact model.

| Mission group | Assigned | Success | No launch | Abort | Timeout | Off target | Collision | Unsafe |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Synthetic v4 | 100 | 100 | 0 | 0 | 0 | 0 | 0 | 0 |
| Synthetic v5 | 100 | 96 | 0 | 4 | 0 | 0 | 0 | 0 |
| Lunar light | 100 | 42 | 58 | 0 | 0 | 0 | 0 | 0 |
| Lunar six-contact | 100 | 42 | 58 | 0 | 0 | 0 | 0 | 0 |
| Fault tests | 16 | 7 | 0 | 9 | 0 | 0 | 0 | 0 |

Travel metrics below use **only pairs in which both runs succeeded**. Each run contributes one observation. Speed is horizontal path length divided by total simulated time, including waits and braking. Energy is the change in stored watt-hours. Position error is the mean of each run’s planar root mean square error. Success differences use all assignments and are expressed in percentage points.

## Synthetic comparison on the same maps

Each of the 25 seeds from 9301 through 9325 appears under two scenarios and two detector settings in each version. Both versions use the light model and a 0.1 s landmark delay. v5 adds a slope penalty, a speed cap and sensor, tilt and scan checks. The comparison measures the combined change. It cannot isolate the effect of the slope penalty.

| Scenario | Detector | Pairs | Both succeeded | v4 only | v5 only | Neither |
| --- | --- | --- | --- | --- | --- | --- |
| nominal | rule | 25 | 25 | 0 | 0 | 0 |
| nominal | tree | 25 | 25 | 0 | 0 | 0 |
| combined | rule | 25 | 23 | 2 | 0 | 0 |
| combined | tree | 25 | 23 | 2 | 0 | 0 |

Across 96 shared successes when switching from v4 to v5, mean speed fell by 0.061 m/s and travel time rose by 6.76 s. Mean energy use rose by 0.0141 Wh and mean position RMSE fell by 0.0063 m.

| Measure | Pairs | v4 | v5 | v5 minus v4 | 95% interval | Valid draws |
| --- | --- | --- | --- | --- | --- | --- |
| Success (%) | 100 | 100.0 | 96.0 | −4.0 | −10.0 to 0.0 | 5000 |
| Time (s) | 96 | 76.56 | 83.31 | +6.76 | +5.39 to +8.15 | 5000 |
| Speed (m/s) | 96 | 0.535 | 0.474 | −0.061 | −0.071 to −0.052 | 5000 |
| Energy (Wh) | 96 | 0.2606 | 0.2748 | +0.0141 | +0.0107 to +0.0176 | 5000 |
| Path (m) | 96 | 36.54 | 36.52 | −0.02 | −0.16 to +0.13 | 5000 |
| Position RMSE (m) | 96 | 0.1214 | 0.1152 | −0.0063 | −0.0119 to −0.0008 | 5000 |

The paired percentile bootstrap draws 25 seed identifiers with replacement 5,000 times using NumPy seed 20261229. Every draw keeps the two scenarios, detector settings and versions together. The denominator for each travel metric is the number of common successes in that draw. Empty draws are undefined. The intervals describe sampling across these synthetic seeds. They omit model uncertainty and do not establish equivalence, even if an interval collapses to zero.

The v5 tilt check stopped 4 runs on seeds 9318 and 9321. Their simulated peak roll ranged from 23.24° to 23.83°. The [guidance check](../+v5/guidance.m) triggers at 23° of measured tilt or an insufficient support reserve. Counting both detectors separately would overstate the number of independent terrain failures. v4 has no corresponding IMU peak in this export, so its arrivals cannot establish that it traversed those slopes safely.

### Travel differences by scenario

Each row gives v5 minus v4 for common successes. The combined case includes a traction disturbance, temporary loss of landmark fixes and obstacle sensing.

| Scenario | Detector | Both succeeded | Time (s) | Speed (m/s) | Energy (Wh) | Path (m) | Position RMSE (m) |
| --- | --- | --- | --- | --- | --- | --- | --- |
| nominal | rule | 25 | +8.44 | −0.100 | +0.0185 | −0.04 | −0.0045 |
| nominal | tree | 25 | +8.55 | −0.101 | +0.0188 | −0.04 | −0.0044 |
| combined | rule | 23 | +4.51 | −0.017 | +0.0084 | −0.03 | −0.0093 |
| combined | tree | 23 | +5.23 | −0.019 | +0.0101 | +0.02 | −0.0071 |

### Fixed rule and guarded tree

For each version, the rule and tree use matched seeds and scenarios. The tree setting requests the frozen v3 model with an onset guard. The controller can fall back to the rule if the model is invalid. The exports record the requested setting and omit the fallback flag. These are closed-loop mission results. They cannot measure detector precision or recall.

| Version | Scenario | Pairs | Both succeeded | Rule only | Tree only | Neither |
| --- | --- | --- | --- | --- | --- | --- |
| v4 | nominal | 25 | 25 | 0 | 0 | 0 |
| v4 | combined | 25 | 25 | 0 | 0 | 0 |
| v5 | nominal | 25 | 25 | 0 | 0 | 0 |
| v5 | combined | 25 | 23 | 0 | 0 | 2 |

| Version | Measure | Pairs | Rule | Tree | Tree minus rule | 95% interval | Valid draws |
| --- | --- | --- | --- | --- | --- | --- | --- |
| v4 | Success (%) | 50 | 100.0 | 100.0 | 0.0 | 0.0 to 0.0 | 5000 |
| v4 | Time (s) | 50 | 78.40 | 77.93 | −0.47 | −1.05 to +0.18 | 5000 |
| v4 | Speed (m/s) | 50 | 0.529 | 0.530 | +0.002 | −0.001 to +0.004 | 5000 |
| v4 | Energy (Wh) | 50 | 0.2659 | 0.2648 | −0.0011 | −0.0025 to +0.0004 | 5000 |
| v5 | Success (%) | 50 | 96.0 | 96.0 | 0.0 | 0.0 to 0.0 | 5000 |
| v5 | Time (s) | 48 | 83.34 | 83.29 | −0.05 | −0.41 to +0.44 | 5000 |
| v5 | Speed (m/s) | 48 | 0.474 | 0.474 | 0.000 | −0.002 to +0.001 | 5000 |
| v5 | Energy (Wh) | 48 | 0.2748 | 0.2747 | −0.0001 | −0.0009 to +0.0010 | 5000 |

The detector settings produced identical success decisions. The paired time and energy intervals include zero for both versions, so the trials offer little evidence that changing the detector improves efficiency on these maps.

## Lunar terrain and the six-contact profile

Both v5 profiles use the rule detector on the same fixed windows. The [elevation grids](LUNAR5.md) provide terrain heights. Friction, beacons and injected obstacles are synthetic. The light profile has a 0.86 m/s speed setting and a 165 s deadline. The six-contact profile uses 0.48 m/s, a 210 s deadline, a different braking setting and a stricter parking check. It integrates six wheel speeds and planar body motion with quasi-static terrain support. These are bundled profile differences. The results do not quantify the accuracy of the physical model or a Simscape solve.

| Region | Profile | Assigned | Success | No launch | Abort | Timeout | Off target | Collision | Unsafe |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Connecting ridge | Light | 25 | 13 | 12 | 0 | 0 | 0 | 0 | 0 |
| Connecting ridge | Six-contact | 25 | 13 | 12 | 0 | 0 | 0 | 0 | 0 |
| Shackleton rim | Light | 25 | 7 | 18 | 0 | 0 | 0 | 0 | 0 |
| Shackleton rim | Six-contact | 25 | 7 | 18 | 0 | 0 | 0 | 0 | 0 |
| Mons Mouton | Light | 25 | 15 | 10 | 0 | 0 | 0 | 0 | 0 |
| Mons Mouton | Six-contact | 25 | 15 | 10 | 0 | 0 | 0 | 0 | 0 |
| Malapert massif | Light | 25 | 7 | 18 | 0 | 0 | 0 | 0 | 0 |
| Malapert massif | Six-contact | 25 | 7 | 18 | 0 | 0 | 0 | 0 | 0 |

| Region | Pairs | Both succeeded | Light only | Six-contact only | Neither |
| --- | --- | --- | --- | --- | --- |
| Connecting ridge | 25 | 13 | 0 | 0 | 12 |
| Shackleton rim | 25 | 7 | 0 | 0 | 18 |
| Mons Mouton | 25 | 15 | 0 | 0 | 10 |
| Malapert massif | 25 | 7 | 0 | 0 | 18 |
| All | 100 | 42 | 0 | 0 | 58 |

| Measure | Pairs | Light | Six-contact | Six-contact minus light |
| --- | --- | --- | --- | --- |
| Success (%) | 100 | 42.0 | 42.0 | 0.0 |
| Time (s) | 42 | 51.42 | 94.34 | +42.92 |
| Speed (m/s) | 42 | 0.622 | 0.347 | −0.275 |
| Energy (Wh) | 42 | 0.1926 | 0.2463 | +0.0537 |
| Path (m) | 42 | 31.81 | 31.90 | +0.09 |
| Position RMSE (m) | 42 | 0.0697 | 0.0685 | −0.0013 |

Across 42 shared successes when switching from light to six contacts, mean speed fell by 0.275 m/s and travel time rose by 42.92 s. Mean energy use rose by 0.0537 Wh and mean position RMSE fell by 0.0013 m.

Both profiles made the same launch decisions and recorded identical terminal outcomes. Matching success counts therefore conceal the time and energy differences among the routes they accepted.

### Variation across regions

Connecting ridge and Shackleton rim were development regions. Mons Mouton and Malapert massif were held out in the [original protocol](PROTOCOL5.md). Prior portable results for these regions were available before this analysis. Windows share geography within each region. The four site counts and the following sensitivity check describe that variation without treating 100 windows as 100 independent regions.

| Windows used | Per profile | Light successes | Six-contact successes | Both succeeded | Time change (s) | Energy change (Wh) |
| --- | --- | --- | --- | --- | --- | --- |
| Development | 50 | 20 | 20 | 20 | +45.01 | +0.0579 |
| Held out | 50 | 22 | 22 | 22 | +41.01 | +0.0499 |
| Omit Connecting ridge | 75 | 29 | 29 | 29 | +44.72 | +0.0651 |
| Omit Shackleton rim | 75 | 35 | 35 | 35 | +40.22 | +0.0419 |
| Omit Mons Mouton | 75 | 27 | 27 | 27 | +43.94 | +0.0549 |
| Omit Malapert massif | 75 | 35 | 35 | 35 | +43.32 | +0.0552 |

Time and energy changes use six contacts minus light on shared successes. Omitting one region at a time checks how strongly each site influences those estimates. These ranges are descriptive. Only two held-out regions are available.

### What the solver recorded

| Profile | Launched | Median wall time (s) | Median real-time factor | Peak pitch (°) | Peak roll (°) | Min support (m) | Nonpositive gaps |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Light | 42 | 0.048 | 1082.72 | 14.13 | 13.27 | n/a | 0 |
| Six-contact | 42 | 0.508 | 194.83 | 14.67 | 15.99 | 0.206 | 0 |

This table includes every launched run, including unsuccessful ones. Real-time factor is simulated duration divided by measured wall time on the test machine. The tilt peaks use simulated IMU samples. Only the six-contact model reports support margin. Gap counts use the logged obstacle clearance independently of the final outcome label.

## Fault responses on one development window

Each fault was applied once per profile on Connecting ridge, window 13. The eight rows are scenarios on one map. They cannot estimate a fault rate. The battery injection caps charge at 14%, so battery depletion in that scenario includes the imposed change.

| Injection | Light outcome and reason | Time (s) | Six-contact outcome and reason | Time (s) |
| --- | --- | --- | --- | --- |
| wall | abort (no route) | 8.45 | abort (no route) | 14.35 |
| battery | abort (energy reserve) | 5.50 | abort (energy reserve) | 5.70 |
| drift | abort (gyro disagreement) | 5.70 | abort (gyro disagreement) | 6.00 |
| blackout | abort (fix timeout) | 17.25 | abort (fix timeout) | 17.25 |
| loss | success (stopped at estimate) | 54.15 | success (stopped at estimate) | 83.15 |
| slip | success (stopped at estimate) | 55.15 | success (stopped at estimate) | 77.45 |
| obstacle | success (stopped at estimate) | 68.45 | success (stopped at estimate) | 112.85 |
| combined | success (stopped at estimate) | 90.75 | abort (gyro disagreement) | 35.40 |

The profiles responded differently in the combined scenario. The log identifies the controller’s reason for stopping but cannot diagnose the underlying physical cause.

## What to test next

A useful follow-up would vary the speed cap and slope penalty independently on new maps while keeping the plant and deadline fixed. Replaying the combined fault with time-aligned gyro, wheel and ground-speed traces would help distinguish sensor disagreement from slip during a turn. The current mission summaries cannot resolve that question.

## Reproduce the tables

Run the four [MATLAB evaluation groups](../evaluateV5.m) from the repository root. The analysis checks each expected assignment key exactly once and refuses partial panels.

```matlab
runStudy5(["lunar" "contact" "paired" "faults"])
```

Run the [analysis script](../tools/native5.py) with Python 3.10 or later and NumPy. Use the archived exports to reproduce this report without running MATLAB.

```sh
python3 tools/native5.py --source documentation/evidence/v5
```

[Paired data](evidence/v5/matlab-paired.csv) · [Lunar data](evidence/v5/matlab-lunar.csv) · [Contact data](evidence/v5/matlab-contact.csv) · [Faults data](evidence/v5/matlab-faults.csv)
