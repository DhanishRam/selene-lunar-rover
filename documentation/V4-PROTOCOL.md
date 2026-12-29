# SELENE 4.0 evaluation plan

## Development and acceptance

Start with the complete v3 varied benchmark at commit `e9bd6ab`. Keep the simulator, 0.05 s tick, sensor noise, landmark cadence, speed, 0.30 rad/s turn limit, battery (0.75 Wh), 10% reserve, 165 s deadline, 0.16 m planning margin and arrival criteria unchanged. Freeze the v3 slip classifier and braking check. Both versions use the same onboard map and sensor boundary. No future barrier coordinates or simulator truth may guide a route.

Use 6101–6112 and 6201–6212 as known regression maps. Investigate all five timeouts and both close passes. Require all seven to arrive with measured swept separation of at least 0.16 m. Replay all 144 cases to check for regressions. Use 6301–6312 for estimator development and other development seeds below 7000 for software tests. Test permanent loss, gyro drift, low charge and no-route stops separately. A protective abort and a timeout count as failed arrivals.

## Fresh comparison

Reserve 7401–7500 for 100 new maps, generated independently using the unchanged `variableTerrain` seed stream. Run v3 and v4 with both fixed and guarded-tree detectors on each of three scenarios. Obstacle has two hidden barriers. Combined adds a slip patch and landmark loss. Delayed uses the two barriers, 100 ms landmark delay and two loss intervals at [5,12) and [24,29) seconds. This gives 600 drives per version. Each map contributes six related cases. Do not count them as independent maps. Do not inspect the fresh results before freezing v4. Save every assignment, including timeouts and aborts. Any subsequent adjustment informed by these outcomes requires new evaluation maps.

Report paired wins and losses, distance to goal, completion, elapsed time, measured charge use, localization error, physical clearance, margin violations, unsafe restarts, fallback, terminal wheel rate, replans and incremental reuse. Compare time and energy on pairs that both completed. The primary goals are no collisions, unsafe restarts, missing models or moving timeouts, no reduction in completed missions, and fewer cases below the margin. Report any misses honestly and distinguish the configured geometric planning margin from a hardware guarantee. Include an independent reference search for the cost model and a timestamp ablation with identical sensor histories.

Use the same 0.16 m margin for the primary comparison. Separately measure the minimum difference between actual swept separation and the controller's requested buffer at each tick. The v4 buffer adds the estimated 95% position ellipse's major radius, so this second diagnostic is stricter and varies over time. Report any shortfalls separately.

All data are synthetic. No score in this study measures placement prospects or physical flight readiness.
