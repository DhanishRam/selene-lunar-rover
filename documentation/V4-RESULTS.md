# SELENE 4.0 · Evaluating route repair and delayed localization

**V4 completed 600 of 600 new drives. V3 completed 580.** The gain came from 20 cases on 12 maps. No case went from arrival to failure. In a separate regression run, V4 completed all five previous timeouts and kept the rover outside the planned 0.16 m margin in the two previous close passes.

## What was held fixed

The [plan](V4-PROTOCOL.md) reserved seeds 7401–7500 before development. V3 was run from the prior export at `e9bd6ab` and reproduced from the shared engine. The v4 comparison ran in a clean export at `fc8a8f4`. The same 100 synthetic maps contributed three scenarios and two detectors each. Sensor streams were seeded identically. The rover's actions can change its subsequent trajectory and observations.

Both versions had 165 seconds, 0.75 Wh, a 10% battery reserve, 0.86 m/s requested speed, 0.30 rad/s turn limit, 50 ms ticks and the same 5.3 m obstacle scan radius. Success required a stop within one metre of the true goal, sufficient charge and no contact. True position and physical separation were used for scoring. Only estimated pose and observed map data entered control. No ML retraining took place.

| Case | V3 arrivals | V4 arrivals | V3 minimum gap | V4 minimum gap |
|---|---:|---:|---:|---:|
| Two barriers | 200 | 200 | 0.784 m | 1.003 m |
| Barriers, wheel slip and landmark loss | 184 | 200 | 0.254 m | 0.925 m |
| Barriers, 100 ms delay and two outages | 196 | 200 | 0.152 m | 1.022 m |

V3 had 18 timeouts, a fix-timeout abort and one off-target stop. Both versions had zero collisions, unsafe restarts and classifier fallbacks. The smallest v4 gap was 0.925 m on map 7482. The smallest difference between swept gap and the changing uncertainty buffer was 0.106 m on map 7483. These minima occurred at different times and on different drives.

## Paired performance

Only pairs where both versions arrived contribute to the time and energy estimates. This excludes the 20 recovered failures, which count in the arrival comparison above. The [independent reader](../tools/audit_v4.py) resamples complete maps 5,000 times, preserving correlations among drives on the same terrain. Uncertainty intervals are approximate, conditional on the simulator and sampling design.

| 580 common arrivals | V3 mean | V4 mean | Mean change, v4 minus v3 | 95% map bootstrap interval |
|---|---:|---:|---:|---:|
| Time | 107.03 s | 86.76 s | −20.27 s | −23.24 to −17.48 s |
| Battery use | 0.3383 Wh | 0.2910 Wh | −0.0472 Wh | −0.0541 to −0.0407 Wh |

V4 was faster in 515 of the 580 pairs and used less energy in 509. Mean distance changed from 40.89 to 40.51 m, while cumulative turning dropped from 16.39 to 10.52 rad. This is consistent with avoiding unnecessary turns. The complete controller comparison cannot attribute the gain to any individual change.

## Why the seven original failures changed

| Seed | Case and detector | V3 | V4 |
|---|---|---|---|
| 6110 | Delayed, tree | Timeout | Arrived in 78.85 s |
| 6111 | Combined, rule | Timeout | Arrived in 115.15 s |
| 6111 | Combined, tree | Timeout | Arrived in 116.45 s |
| 6111 | Delayed, rule | Timeout | Arrived in 99.95 s |
| 6111 | Delayed, tree | Timeout | Arrived in 99.95 s |
| 6208 | Combined, rule | Gap 0.099 m | Gap 1.131 m |
| 6208 | Combined, tree | Gap 0.120 m | Gap 1.132 m |

On map 6110 the old controller repeatedly returned to a rounded grid point after partial scans. It accumulated 35.51 rad of turning. V4 registered every newly seen cell, but stopped to repair the route only when a scan threatened the remaining path. Where the first corner could be reached directly with clearance, the rover skipped the rounded anchor. Turning dropped to 8.94 rad. The controller still stopped for genuine hazards and kept the original deadline.

On 6208 a detour passed close to a surveyed hazard. V4 checks both surveyed obstacles and newly scanned cells. It sets the physical clearance request to 0.16 m plus the major radius of the estimated 95% position ellipse. Grid paths protect a centre-to-centre radius of at least 1.45 m, enlarged by the clearance request and body radii when necessary. The forward-speed cap accounts for reaction distance and braking. Large uncertainty triggers a wait for two fresh, consistent corrections. The estimated ellipse depends on the assumed sensor model.

## Component checks

- [Energy planning](ENERGY4.md) includes a reference Dijkstra implementation, a test for steering while moving, independent battery integration and a 48-map nominal comparison. Forecast error and actual energy use measure different things.
- [Timestamped localization](ESTIMATION4.md) reduced mean position error on paired delayed replays. At 100 ms, aggregate RMSE fell from 0.2255 to 0.1904 m while the largest instantaneous error rose from 0.9413 to 1.0288 m. On the live obstacle-only subset the median per-drive RMSE also rose slightly, from 0.0610 to 0.0651 m.
- The [C++17 detector](../portable/README.md) matched the MATLAB implementation on three sensor recordings. The comparison measures implementation agreement. Detection performance on fresh maps is a separate question.
- The [safety tests](../tests/checkNavigation4.m) exercise low charge, gyro disagreement, permanent landmark loss, a wall and combined faults under both detectors. These protective stops are outside the 600 arrival cases.

## Evidence and limits

[Regression V3](evidence/v4/regression-v3.csv) · [Regression V4](evidence/v4/regression-v4.csv) · [Fresh V3](evidence/v4/fresh-v3.csv) · [Fresh V4](evidence/v4/fresh-v4.csv)

The [terrain generator](../terrain/variableTerrain.m) screens for feasible routes under a reference planner. Obstacles appear as correctly registered grid cells. There is no raw lidar reconstruction, suspension, validated wheel-soil model or onboard timing trial. The results cover 100 distinct fresh maps and six related missions per map. They do not show that every future mission will succeed.

To reproduce, run `evaluateV4('regression')` and `evaluateV4('fresh')` in MATLAB. Run `python3 tools/audit_v4.py --folder results/v4` from the project root. Omitting the folder audits the committed files. Keep the previously tested maps for regression and reserve new seeds for future design decisions.
