# Portable navigation experiment

**Both policies reached 22 of the 50 held-out destinations.** Each refused the other 28 before launch because a fixed endpoint lay inside an inflated exclusion. Every accepted route across the four lunar sites was a straight 32 m line. This is evidence about dispatch, speed control and simulated localisation. These windows do not test the ability to choose a detour. The slower grade policy used 15.3% more energy on the held-out pairs without materially reducing peak pitch or roll.

[Locked design](PROTOCOL5.md) · [All 1,200 assignments](evidence/v5/nav-trials.csv) · [Aggregates](evidence/v5/nav-summary.json) · [Example sensor history](evidence/v5/nav-drive.csv) · [Terrain provenance](LUNAR5.md)

## What ran

The [Python harness](../tools/nav5.py) runs the companion's [pose estimator and waypoint follower](../ros2_ws/src/selene_ros/selene_ros/core.py), a four-neighbour A* search, a planar actuator model and the [C++17 slip detector](../tools/nav5_slip.cpp). The historical MATLAB controllers, independent [incremental search test](PLANNERS5.md), six-contact plant, Simscape and ROS 2 transport have separate evidence. The reference below is a distance-minimising policy implemented in Python. Comparing these numbers with historical v4 success rates would confound map selection, estimator, vehicle and policy.

The primary experiment paired two policies on 600 maps. The synthetic maps use unscreened seeds 8501–9000 with undulations, craters, outcrops and two barriers. The 100 lunar maps are fixed windows from four NASA products, 25 per region. The held-out sites were kept out of policy development. No endpoint was relocated. Both policies launched on exactly the same maps. The table gives counts **per policy**.

| Population | Assigned | Arrived | Excluded endpoint | Disconnected | Protective stop | Deadline | Unsafe |
|---|---:|---:|---:|---:|---:|---:|---:|
| Synthetic | 500 | 481 | 7 | 12 | 0 | 0 | 0 |
| Connecting ridge, development | 25 | 13 | 12 | 0 | 0 | 0 | 0 |
| Shackleton rim, development | 25 | 7 | 18 | 0 | 0 | 0 | 0 |
| Mons Mouton, held out | 25 | 15 | 10 | 0 | 0 | 0 | 0 |
| Malapert massif, held out | 25 | 7 | 18 | 0 | 0 | 0 | 0 |

In the 1,200 primary assignments, 1,046 traverses moved and arrived, with 154 no-launch decisions. Of the moving runs, 84 used lunar grids and 962 used synthetic grids. No-launch decisions have zero ticks and empty motion metrics. They do not count as successes or collisions. Zero observed unsafe outcomes in this simplified test cannot establish a real-world safety probability.

## Paired differences on common arrivals

Each pitch or roll entry is the mean of individual drives' largest absolute local inclination. The position error column in the CSV is each drive's root-mean-square planar error in metres. Only maps on which both policies arrived contribute to the differences. For the 481 synthetic pairs, 5,000 map-level resamples with replacement use seed 20261228. The intervals are the 2.5th and 97.5th percentiles for grade minus distance, conditional on these maps and this simulator. They do not account for model error or multiple testing. The two held-out sites provide descriptive results only.

| Metric | Synthetic distance | Synthetic grade | Difference and 95% interval | Held-out distance | Held-out grade |
|---|---:|---:|---:|---:|---:|
| Travel time (s) | 91.20 | 101.32 | +10.12 [9.32, 10.94] | 52.83 | 66.68 |
| Battery use (Wh) | 0.30234 | 0.32044 | +0.01810 [0.01619, 0.02004] | 0.19959 | 0.23017 |
| Distance (m) | 39.307 | 39.355 | +0.048 [−0.022, 0.119] | 31.764 | 31.771 |
| Peak pitch (°) | 10.70 | 9.02 | −1.68 [−1.85, −1.51] | 6.47 | 6.47 |
| Peak roll (°) | 10.52 | 8.83 | −1.69 [−1.89, −1.50] | 6.51 | 6.57 |
| Position RMSE (cm) | 4.84 | 4.27 | −0.57 [−0.60, −0.53] | 6.08 | 4.94 |
| Minimum gap bound (m) | 1.088 | 1.060 | −0.028 [−0.034, −0.022] | 1.209 | 1.209 |

The smallest gap bound across primary drives was 0.734 m. The largest instantaneous localisation error was 0.281 m. The synthetic tilt improvements coincided with longer drives and lower mean gap bounds. The held-out trajectories had fewer opportunities to trade distance for grade. More time also allows more simulated landmark updates. These data cannot separate the effects of route cost and speed capping. A follow-up should vary those independently on new regions with multiple feasible routes.

## Separate fault tests

The [lunar fault panel](evidence/v5/nav-faults.csv) repeats Connecting ridge window 13 under five sensor seeds 9701–9705 and both policies. The [additional synthetic panel](evidence/v5/nav-synthetic-faults.csv) uses ten new seeds 9011–9020 and both policies. The additional synthetic panel was added after counting the primary launches. Neither panel contributes to the paired estimates above.

| Scenario | Lunar assignments | Synthetic assignments | Observed outcome |
|---|---:|---:|---|
| Baseline schedule | 10 | 20 | 30 arrivals |
| Additional slip from 6 to 12 s | 10 | 20 | 30 arrivals |
| Landmark blackout from 5 s | 10 | 20 | 30 protective stops |
| Command loss at 6 s | 10 | 20 | 30 protective stops |
| 0.19 Wh initial charge | 10 | 20 | 30 protective stops |

All 150 moved. The 90 protective stops were stationary, above reserve and clear of exclusions. The portable command-loss case latches zero demand at the scheduled time. [The communication tests](ROS5.md) address the watchdog itself. This panel contains no middleware traffic. Across both primary and supplemental panels there were 1,062 moving synthetic simulations and 134 moving simulations on lunar grids. Repeated conditions share terrain maps.

## Detector trade-off

Each controller history goes through all three detectors offline. The alerts do not influence commands in this experiment. A positive label requires mean imposed loss ≥20% and mean absolute centre rim speed above 0.15 m/s over the last ten ticks, or the available five at the first decision. Each window ends every 0.25 s. On even seeds the simulator adds 38 percentage points of loss from 8 to 11 seconds, including on lunar terrain. Neither the loss model nor labels are measurements from the Moon.

The held-out grade-policy histories contain 5,858 windows across 22 drives. Of those windows 152 met the label definition. The overlapping windows and repeated histories are dependent. Do not interpret them as independent events or quote these rates as hardware performance.

| Detector | TP | FP | FN | TN | Precision | Recall | F1 |
|---|---:|---:|---:|---:|---:|---:|---:|
| Fixed deficit ≥0.20 | 149 | 1 | 3 | 5,705 | 0.993 | 0.980 | 0.987 |
| Raw frozen tree | 133 | 0 | 19 | 5,706 | 1.000 | 0.875 | 0.933 |
| Tree, onset and hold | 152 | 28 | 0 | 5,678 | 0.844 | 1.000 | 0.916 |

The fixed rule uses the detector's integrated acceleration versus encoder-speed deficit. Its threshold parallels the label definition and the simulator supplies gravity-compensated acceleration, favouring that baseline. It is distinct from the v4 fixed rule. The frozen tree receives the portable estimator's longitudinal correction instead of an EKF residual. This feature shift, overlapping labels and 0.8 s hold affect the comparison. The guarded detector caught more positives at the cost of more false alerts. For all 481 synthetic grade trajectories, fixed, raw and guarded F1 were 0.937, 0.940 and 0.845 respectively. No retraining took place.

## Mechanics and scoring

- Synthetic surface gradients use the metre-spaced height field. Lunar inclinations use native 5 m neighbourhood fits mapped to the planning lattice. Grade ≥15°, local detrended RMS ≥1 m, unknown cells and edges are excluded. Dilating by a 3×3 kernel protects one neighbouring cell. All mapped hazards are known at dispatch. Obstacle discovery, delayed EKF replay and active slip recovery belong to other tests.
- The start and goal are (2,12) and (34,12) m. Each edge costs one for distance search. Grade search adds 0.9 times destination gradient magnitude, 0.35 times roughness in metres and positive climb work divided by 18 J. The work term uses 27.2 kg, 1.62 m/s² and 78% efficiency. These cost weights are design assumptions. Manhattan distance is an admissible lower bound. Straight runs are compressed to waypoints at turns.
- The 20 Hz light plant rate-limits rim speed using a 0.14 m radius, 0.58 m track and 9/16 rad/s² acceleration/braking limits. Baseline fractional loss is 0.02 plus 0.20 times local gradient and 0.05 times roughness, capped at 0.15 before injected slip. The nominal cap is 0.66 m/s. Grade control reduces that cap linearly by up to 40% at the 15° limit using estimated position on the prior map.
- Identical tick-indexed noise is seeded by terrain or trial seed plus 200000. Rim velocity noise is 0.002 m/s, gyro noise 0.003 rad/s with a 0.0005 rad/s bias, compensated acceleration noise 0.01 m/s² and battery fraction noise 0.0002, all standard deviations. Initial and 2 Hz landmark fixes have 0.025 m noise per coordinate. The companion filter blends 68% of each subsequent position innovation and integrates gyro yaw and mean rim speed. Only noisy sensors and the map inform policy. A fix older than 1.25 s, a measured battery below 11.5%, a command-loss event or a deadline triggers zero demand.
- Battery consumption adds 8 W idle load, resistance of 6 N plus 8 N per metre of roughness, yaw cost of 1.1 W per rad/s, slip cost of 4 W per m/s lost rim travel and uphill work without regeneration. Roll and pitch follow the surveyed normal in the heading frame. Static tip checks use a 0.283 m CG height and 0.40 by 0.29 m support half-dimensions. Neither dynamic load transfer nor wheel-scale contact enters this campaign.
- The gap bound subtracts half a tick's displacement and both radii (0.38 m and 0.41 m) from the closer endpoint distance. Nonpositive bounds are resolved by exact nearest-point projection on each linear segment. The resulting bound applies only to the proxy exclusions. The DEM cannot resolve actual rover-scale rocks.
- Arrival requires a measured low-speed stop, truth distance within 1 m, adequate charge and no unsafe condition. The 165 s deadline reserves ten final ticks for braking. A moving termination, map exit, tip violation, contact or reserve breach takes precedence over all other outcomes.

## Reproduce and audit

The measured environment was Apple silicon, Python 3.13.5, NumPy 2.5.3 and Apple clang 21. A C++17 compiler callable as `c++` is required. No online service is needed. Run these commands at the project root.

```sh
python3 -m unittest discover -s tests -p 'testNav5*.py' -v
python3 tools/nav5.py
python3 tools/nav5.py --analyse-only
```

The default output is `results/v5/nav`. The [host record](evidence/v5/nav-host.json) measured 19.88 s elapsed, 14.57 CPU seconds and 120,651,776 B peak process RSS for the primary panel, excluding compiler invocation, supplemental tests and file writing. The second run reproduced every non-timing field in all 1,350 rows and the example trace byte for byte. The canonical primary digest is stored in the summary. Floating-point results can differ across platforms.

Median planning latency among launched synthetic runs was 0.42 ms for distance and 1.34 ms for grade. Median simulated-time to wall-time ratios were 7,396 and 6,560 respectively. Timings include host overhead. Embedded latency remains unmeasured. Planning includes inflation, endpoint checks and A*. Each drive's wall time includes scoring, C++ inference and clearance checks. The per-drive record excludes initial map construction, while the panel timing includes it.
