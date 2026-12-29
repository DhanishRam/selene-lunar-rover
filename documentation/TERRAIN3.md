# Varied terrain in SELENE 3

Run these commands from the repository root in MATLAB.

```matlab
setupSelene
c = selene3Config(6111,'obstacle','rule','varied');
[m,hid] = variableTerrain(c);
showTerrain(m);
metrics = checkTerrain3();
disp(metrics)
```

Use `'combined'` for the same map with additional faults. The varied scenario has a 165 s deadline and 0.75 Wh initial capacity. The original `seededTerrain` generator and archived campaigns are separate.

## How the maps are made

Coordinates are integer metres east and north on a 37 × 25 grid. MATLAB indices are row `y+1` and column `x+1`. All boundary cells are blocked. Launch is at x = 2–5 and the goal at x = 31–34, with independent y values from 7 to 17. The rover starts heading east.

A private Mersenne Twister stream uses the map seed. Each candidate combines rolling relief, 15 craters with raised rims, a central boulder field and scattered rocks. The slope limit excludes steep cells. A traversal penalty combines gradient magnitude, surface variability and an extra cost for cells adjacent to a surveyed hazard. The planner chooses the crossing. Its first eastward leg must cover at least 5 m.

The two vertical obstacles contain 3, 5 or 7 cells each. The first intersects the initial plan at x = 12–14. The second intersects the revised plan at x = 24–26. Each centre can shift one cell north or south. Generation deliberately places these hazards on planned crossings so the maps exercise replanning. This is a synthetic challenge set and gives no estimate of natural obstacle frequency.

The survey `m` contains the elevation, slopes, rocks, blocked cells, traversal cost, landmarks and endpoints. Simulator data `hid` holds the traction field, slip patch, severity and the two coordinate arrays in `hid.panels`. The first is also available as `hid.panel`. The separate `hid.wall` closes all 25 rows at that first crossing for a no-route check. Only sensed cells should enter the rover's map.

## Feasibility and reproducibility

For a fixed seed and slope limit, the generator uses the same reference planner and budget regardless of the chosen method, detector, sensor noise or injected faults. It checks routes from launch with zero, one and two panels known. It also checks each revised plan from the first integer point within 5.3 m of the next panel. Each complete panel receives a one-cell buffer. The nominal route centreline must remain at least 2 m from occupied cell centres. That leaves at least 1.05 m beyond the combined 0.95 m body, obstacle and planning allowance. A rejected candidate advances the same stream. Exhausting 80 candidates raises a terrain error.

`checkTerrain3` checks repeatability across configurations, preservation of the global random stream, map geometry, panel placement, swept clearance, budget and route diversity. It also joins the successive approach and detour legs. The time estimate uses 0.75 m/s, 3 s per waypoint and 18 s for delays. The energy estimate sums idle, travel, uphill, slip and turning costs and checks the stop allowance and reserve separately.

Across the 12 development seeds 6101–6112 in MATLAB R2026b, all checks passed.

| Quantity | Observed range |
|---|---:|
| Initial plan | 30–39 m, 1–3 turns |
| Successive complete-panel plans joined at discovery | 35–49 m, 4–7 turns |
| Additional travel relative to each initial plan | 0–12 m |
| Estimated duration of the joined route | 85.3–110.3 s |
| Estimated energy use of the joined route | 0.289–0.382 Wh |

Seed 6111 starts with a 37 m route and one turn. Successive discoveries raise this to 49 m and seven turns. Seed 6107 keeps the same 35 m distance and takes five turns instead of two. Equal-length paths can still require a change of course.

These checks use ideal positions and reveal a whole panel at its first observation. The live mission sees partial geometry and uses estimated poses, limited acceleration and braking. Its path, number of replans, timing, energy and final outcome can differ. Use the mission log to assess those outcomes.

## Live traverses

Run `T = evaluateTerrainV3()` to reproduce [144 live drives](evidence/varied.csv). Seed ranges 6101–6112 and 6201–6212 supply 24 maps. For each map and each detector, the rover gets three scenarios. Obstacle uses two hidden barriers. Combined adds slip and landmark loss. Delayed uses two barriers plus a 100 ms landmark delay and two loss intervals. The `tree` label in this table means the tree with the braking check.

| Scenario | Fixed rule arrivals | Guarded tree arrivals | Timeouts across both |
|---|---:|---:|---:|
| Obstacle | 24 / 24 | 24 / 24 | 0 |
| Combined | 23 / 24 | 23 / 24 | 2 |
| Delayed | 23 / 24 | 22 / 24 | 3 |

Five drives failed to arrive within the 165 s deadline. Four occurred on seed 6111 and one on seed 6110. All 72 drives on the additional 12 maps arrived. The test checks that newly reported cells were physically within 5.3 m, earlier observations persisted and the log never introduced cells outside the two barriers. A changed route can bypass a barrier without sensing it. All but one drive registered cells from both.

On the first practice run, sharp rotations during slip caused sustained disagreement between wheel yaw and gyro measurements. The varied profile now limits requested yaw to 0.30 rad/s while retaining the original emergency thresholds. That trades time for less aggressive steering. Observed replanning counts ranged from three to ten. Dijkstra prices the planned turns using the original estimate, which can underestimate the duration of these slower turns.

The [first timeout check](evidence/varied-before-braking.csv) found three runs with moving wheels at the deadline. The time budget now reserves ten 50 ms ticks for a stop from the maximum shaft speed. All five timeouts remained failures and ended at rest in the repeat. There were no collisions or unsafe restarts. Two combined drives on seed 6208 passed within the 0.16 m planning allowance, reaching 0.099 m for fixed rules and 0.120 m for the guarded tree. Positive separation alone does not guarantee that the planned clearance survives tracking error.

## Sensor stress controls

```matlab
c = selene3Config(6111,'nominal','tree','varied');
c.v3.fixDelay = .10;
c.v3.blackout = [5 12; 24 29];
q = runMission(c);
disp(q.summary)
```

The simulator delays the entire landmark packet by a whole number of ticks. Each blackout is a half-open interval in seconds at acquisition time. An in-flight packet can arrive after a blackout begins. The estimator treats delivered packets as current measurements. It does not rewind its history. A nonzero `c.v3.gyroDrift` adds a bias ramp in rad/s². `runV3Tests` checks delay, repeated loss, sustained loss, gyro disagreement, first visibility, manual panel injection, repeatability and a deadline stop.
