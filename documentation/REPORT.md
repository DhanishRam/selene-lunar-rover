# SELENE 1.0 · Autonomous navigation study

Historical results from the 3,000-drive baseline. See the [v2 detector study](LEARNING.md) and the [current v3 project](../README.md) for later work.

**The recovery controller reached all 200 assigned final goals.** The wheel-only controller arrived in 80 and basic sensor fusion in 120. The simpler controllers often stopped safely before reaching the goal.

![Held-out results by condition and position error on the 200 recovery drives](evidence/legacy/v1/performance.png)

## Study design

Forty generated maps each contributed five operating conditions, five repetitions and three methods. The [outcomes by split](evidence/legacy/v1/outcomes.csv) account for all 3,000 assignments. The development set had 24 maps, validation eight and final evaluation eight. The 600 final drives represent 200 matched scenarios on eight landscapes. They share terrain and sensor streams. These percentages cannot establish statistical significance or real-world reliability.

| Method | Final arrivals | Controlled aborts | Stopped off target | Collisions | Timeouts | Unsafe restarts |
|---|---:|---:|---:|---:|---:|---:|
| A · Wheels | 80 | 92 | 28 | 0 | 0 | 0 |
| B · Filter | 120 | 80 | 0 | 0 | 0 | 0 |
| C · Filter and recovery | 200 | 0 | 0 | 0 | 0 | 0 |

An arrival required the controller to finish at rest within 1 m of the true goal by 108 s with at least 10% charge and no contact. The controller used estimates to stop. Only the scorer evaluated true terminal distance. Collisions took precedence over other results. C exceeded the target of 180 arrivals by 20.

The original summaries break down outcomes [by condition](evidence/legacy/v1/conditions.csv) and [by map](evidence/legacy/v1/maps.csv). The [failure index](evidence/legacy/v1/failures.csv) lists the 1,000 unsuccessful drives across all three splits. Filter on `split = final` to inspect the 200 unsuccessful drives in the table above.

### What changed the outcome?

All methods finished 40 nominal and 40 obstacle cases. During slip, A aborted in 12 and stopped outside the one-metre goal radius in 28. B and C completed all 40. The largest difference came from temporary landmark loss. A and B deliberately abort after the protective age limit. C waits for two consistent fixes and then resumes. All 80 final cases involving a blackout were recovered by C. The comparison therefore measures a specific policy change, including the ability to restart after reacquisition.

### Position accuracy

Two estimators replayed the same 215,610 post-motion observations across 200 final C missions totalling 10,780.5 simulated seconds. Both agreed with their online histories. We averaged squared planar error within each drive, gave each drive equal weight and took a square root. The [replay totals](evidence/legacy/v1/estimation.csv) show a root mean square error of 2.7930 m for wheel odometry and 0.1291 m for the filter. The **95.38% reduction** exceeded the 30% objective. This comparison uses C trajectories throughout. The arrival counts above measure how each method performed while driving.

## Route verification

![The shortest and terrain-aware routes on the reference grid, followed by the detour around a partial wall](evidence/legacy/v1/reference.png)

The supplied 61 by 41 grid uses y + 1 for rows and x + 1 for columns. The starting cell is free of entry cost. Four-neighbour A* with a Manhattan lower bound and Dijkstra agree. The shortest path travels 70 m and costs 134.911 under terrain pricing. The terrain optimum travels 96 m and costs 108.045. A partial wall leaves 72 m costing 114.942 from (30,40). The complete wall returns no path and zero forward demand.

The continuous planner searches directed cell states with a positive-weight Dijkstra implementation. It prices distance, electronics time, estimated slip, terrain resistance and heading changes in watt-hours. It checks the join from an estimated pose to the grid and reserves 0.012 Wh for stopping in addition to the charge floor. A newly observed panel receives an extra cell of clearance. The policy checks the observed front range before proceeding and limits route retries to three. Swept disc separation is checked independently for scoring.

## Dynamics and estimation

![Traversal penalties, obstacles and elevation for synthetic terrain seed 901](evidence/legacy/v1/terrain.png)

The simulator advances every 0.05 s. Waypoint updates normally occur every 0.1 s with immediate overrides and measurement updates. Available landmarks report range and bearing once per second. Each noise source has its own stream indexed by tick. Using the same noise arrays across matched scenarios avoids shifting a future reading when a method stops or loses a fix.

A 0.14 m wheel radius, 0.58 m track and 0.48 Wh battery define a deliberately short experiment. Forward speed is limited to a nominal 0.86 m/s. Each encoder measures shaft travel, while slip reduces actual ground travel. Midpoint integration uses the differential ground velocities. The power model adds 8 W idle, resistance times absolute speed, a turn load and lost rim travel. The models agreed on nine 60 s comparisons. See [model assumptions and measured discrepancies](DYNAMICS.md).

The four-state filter predicts x, y, heading and gyro bias. It integrates encoder speed and bias-corrected yaw rate. Position uncertainty grows with motion and disagreement. Landmark updates use analytic derivatives, angular wrapping, a normalised innovation gate of 16, a linear solve and Joseph covariance correction. The controller slows after 1.6 s without a correction, stops at 4.2 s and limits the wait for reacquisition to nine seconds. The drift guard substitutes wheel yaw during strong disagreement and latches a protective stop if disagreement persists.

### Safety is a separate result

All [15 deliberate stop cases](evidence/legacy/v1/cases.csv) passed across A, B and C. The cases cover an impassable wall, insufficient battery, prolonged blackout, gyro drift and compound faults. Each ended at zero shaft speed without an unsafe restart or contact. No collisions occurred in the 3,000 scored drives. The smallest swept gap in the entire baseline was approximately 7.55 cm for method A. These are outcomes of specific simulations.

## Limits and next experiment

The v1 generator varied crater relief, rocks, traction, beacon geometry and launch latitude while protecting a simple eastward corridor. All nominal plans travelled 32 m and the planned bypass was 44 m. The controller received the full geometry of a panel on first detection. Terrain heights influenced cost without suspension dynamics. The fixed slip patch, scripted blackout and conservative abort rules limited the diversity of the test. The [v3 project](../README.md) reports its new terrain and detector checks separately.
