# Directional energy planning

The v4 rover plans over four possible arrival directions at each free cell. A turn changes both the time and battery cost of the next move. The [planner](../+v4/energyRoute.m) prices these costs before selecting the route. The original [v3 planner](../navigation/energyRoute.m) used 1.25 rad/s for its turn estimate and applied a corner surcharge after the search. The varied-terrain controller limits yaw to 0.30 rad/s.

## How close was the launch estimate?

Mean absolute error fell from **0.004515 Wh to 0.003227 Wh** across 48 nominal development maps. Each version used its own launch plan and drove under its own controller. The initial routes matched on 42 maps. All 96 drives arrived.

| Maps | v3 mean absolute error (Wh) | v4 mean absolute error (Wh) |
|---|---:|---:|
| 6101–6112 and 6201–6212, used to diagnose overestimation | 0.005003 | 0.003050 |
| 6551–6574, added after the correction | 0.004026 | 0.003404 |
| All 48 | 0.004515 | 0.003227 |

[measureEnergy4](../tests/measureEnergy4.m) uses the fixed rule, varied terrain and no scheduled faults. Sensor noise and ordinary traction variation remain active. It subtracts final stored energy from launch energy and cross-checks this against integrated power. A positive signed error means the estimate exceeded consumption. V4 overestimated on 42 drives and underestimated on six. Its largest absolute error was 0.006853 Wh. The prediction is an estimate, so the controller still keeps a separate battery reserve.

The [CSV](evidence/v4/energy.csv) also prices each initial route three ways against the same drive's measured consumption. On the 48 routes chosen by v4, mean absolute error was 0.005125 Wh with v3 pricing, 0.008532 Wh with the first v4 calculation that counted turning and translation separately, and 0.003227 Wh with the corrected calculation. These are development results. The comparison measures forecast accuracy and does not imply lower energy consumption.

## Reproduce the checks

Run from the project root in MATLAB. These commands leave the committed [drive measurements](evidence/v4/energy.csv) untouched.

```matlab
setupSelene
checkEnergy4()
T = measureEnergy4();
for version = 3:4
    rows = T(T.version==version,:);
    disp([version mean(rows.absErrorWh) max(rows.absErrorWh)])
end
```

## Charging for motion

A one-metre step pays for idle power during travel, rolling resistance, destination terrain, positive elevation gain and predicted slip. At wheel speed `v` and slip fraction `s`, forward speed is `v(1−s)`. The two wheels together lose `2s/(1−s)` metres of rim travel per ground metre. The model adds the idle cost of accelerating and braking once per straight leg. The time lost relative to cruising is half the sum of ramp durations. The model converts joules to Wh by dividing by 3,600.

The first v4 calculation overestimated battery use on all 24 diagnostic maps. [followRoute](../navigation/followRoute.m) begins advancing during the final 0.60 rad of a turn. Charging for all turn time in addition to cruising charges idle power twice during that overlap. With turn angle α, yaw limit ω and `u = min(α, 0.60)`, integrating the proportion of cruise speed lost gives

```text
additional seconds = (α − u + u³ / (3 × 0.60²)) / ω
turn energy in Wh = (idleW × additional seconds + turnW × α) / 3600
```

For a right-angle turn at 0.30 rad/s, the adjustment removes 1.33 s of double-counted time. The full yaw work remains. This approximation assumes constant yaw rate and an unobstructed speed command. Short legs, slowdowns, steering error and localization stops can all change actual energy use.

## Repairing a plan

The reverse search stores remaining cost for every pair of cell and incoming direction. The four goal labels are zero. Each other label is the lowest cost of taking a cardinal step and following the stored route from the neighbour. A blocked transition costs infinity.

When a scan changes the graph, the planner compares the directed edge costs with the previous snapshot. It invalidates labels that underestimate the best remaining cost and revisits their predecessors. A second pass propagates improvements from the edited and invalidated cells. Every valid step has positive physical cost, so a finite optimal route descends strictly toward the goal. The update stops once no predecessor changes. A new grid size or goal starts a fresh search.

The planner returns a cache for the next call. It accepts a new pose and heading without rebuilding the cost table. The mission calls it through [v4.plan](../+v4/plan.m) after a threatened route has triggered braking. The separate [v3 D* Lite experiment](PLANNERS.md) used a priority queue and terrain entry costs. This implementation uses batches of directional Bellman updates.

| Output | Meaning |
|---|---|
| `path`, `d` | Compressed waypoints and predicted travel in metres |
| `wh` | Search objective in Wh, including optional per-cell risk charges |
| `stats.energyWh`, `stats.riskWh` | Predicted battery use and the separate risk contribution |
| `stats.seconds` | Predicted traversal time in seconds |
| `stats.expanded` | Directional label changes, including invalidations and repeated updates |
| `stats.reused` | The caller supplied a compatible cache |
| `stats.directEntry` | The rover can drive from its continuous pose to the first corner or goal |

An unreachable destination returns an empty path and infinite travel, energy and time. The rover can reuse the cache after a blocked route reopens.

## Search verification

[checkEnergy4](../tests/checkEnergy4.m) constructs an independent forward graph and runs fresh Dijkstra searches. It compares energy to within 10⁻¹¹ Wh, then checks the actual path, battery cost and traversal time. Fixtures cover heading changes, slow turns, obstacle additions and removals, goal blockage, risk charges, mixed changes in elevation and traction, and a moving start.

On development map 6111, adding the complete first panel at launch required 2,442 label changes to repair the prior table. Starting from scratch on the edited map took 4,292. The paths and costs agreed. Repeating the query changed zero labels. This fixture uses a complete panel to make the edit reproducible. During a drive, only observed cells enter the map.

For an off-grid pose the optional shortcut bypasses the rounded anchor if a swept disc clears every known obstacle. It uses the larger of nominal and requested connector clearance. A blocked shortcut falls back to the anchor, subject to the same clearance check. The shortcut is priced after selecting the grid route, using the first leg's mean energy per metre and the revised turn angles. The Dijkstra optimality comparison applies only to grid states.
