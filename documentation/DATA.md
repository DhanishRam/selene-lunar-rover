# Results and replay guide

Every scored split has a manifest in MAT and CSV, a feasibility table, one checkpoint per key and a compact summary. The manifest is constructed before its first assigned run. A key contains the phase, map, condition index, repetition and policy. F1 through F5 denote nominal, slip, landmark loss, new obstacle and combined faults. Seed and repetition determine the sensor noise stream. Mission engine versions are stored alongside each input.

The checkpoint variables are `c` (configuration), `events`, `summary` and `payload`. Every failure, every final C trial and a sample of other successes has a complete trace. The C development and validation records also store causal features, labels and rule decisions. Other successes are reproduced from their configurations with `replayRun`. Retain the entire results directory with its original relative paths when restoring from an archive.

| Trace field | Contents |
|---|---|
| t | Post-step simulation time in seconds |
| truth | x, y, heading, left and right shaft rate, charge in Wh. Used for simulation, offline evaluation or review. |
| obs | Left and right rim speed, gyro rate, acceleration, landmark identifier, range, bearing, observed clearance, battery. Landmark zero and NaNs indicate a missing observation. |
| commands | Shaft targets applied during that tick, in rad/s |
| estimate, ekf, wheel | Selected pose, four-state posterior and independent encoder-only pose |
| cov | xx, xy, yy position covariance components |
| flags | Slip alert, overdue correction, gyro disagreement, registered panel |
| plans | Time, route, observed panel, expected Wh, distance in metres |
| events | Time, state, previous state, reason and evidence. Evidence contains sensed clearance, fix age, Wh, slip alarm and measured yaw rate. |
| X, label, alarm | Half-second feature windows sampled four times per second, offline truth label and current detector output |
| clearance | Swept physical separation in metres, used only for scoring |

In summary tables charge is a fraction. The paired comparison reports tree minus rule in seconds and percentage points on successful pairs. Missing pair differences are intentional when either drive did not arrive. The error table uses complete final C traces, including any failed missions. Freeze snapshots contain source text and assigned manifests. The separate safety table records commanded stop time, terminal decision time, closest separation and terminal shaft speed.

## Source checkout versus full archives

The v3 and v4 checkouts ship compact CSVs and model fixtures. The older checkpoint layout above applies to the local v1 and v2 archives, or to a separate full rebuild with `runStudy(2)`. Commands such as `replayRun`, `verifyRelease` and `generateReport` need those checkpoints. To explore a new interactive log from the checkout, start with `q = runMission(selene4Config(6111,'combined','tree','varied'))`.

The field `q.X` retains the eight v2 features for measurement and comparison. The v3 tree reads `q.sensorFeatures` in the order in [names.m](../+v3/names.m). The optional onset check reads the most recent acceleration and encoder samples. A missing model sets `q.summary.fallback`. The dashboard displays that state.

The [confirmation table](evidence/confirmation/trials.csv) has one row per seed, cruise speed, condition and policy. `wheelRatio` scales the extra slip applied to the second wheel. `minGap` is physical separation in metres. `minutes` covers sampled windows. `meanDelay` is in seconds and is missing if no episode matched. `overlap` counts samples with both a positive label and an active alert. Aggregates use total counts divided by the corresponding exposure or episode counts. Run `setupSelene; checkEvidence()` to reconstruct the summaries from the checked-in rows.

The initial and confirmation CSVs identify the tree alone as `tree` and the combination as `guarded`. In the dashboard and in [varied.csv](evidence/varied.csv), selecting `tree` includes the onset check. Set `c.onsetGuard = false` in a tree configuration to isolate classifier output.

## V4 telemetry and comparisons

Each [fresh assignment](evidence/v4/fresh-v4.csv) pairs with the [baseline](evidence/v4/fresh-v3.csv) by seed, scenario and detector. Each map contributes six rows per version. The [evaluation](../evaluateV4.m) also writes the same columns for regression runs.

| Field | Interpretation |
|---|---|
| `q.fixStamp`, `q.fixAccepted` | Landmark acquisition tick, zero when absent, and a separate flag for an accepted correction. Multiply a nonzero stamp by `q.config.dt` for seconds. |
| `q.margin` | Requested separation at each tick, in metres. V4 adds the major radius of the estimated 95% position ellipse to 0.16 m. |
| `q.search` | One record per plan. `time` and `margin` give the planning instant and requested separation. `seconds` and `energyWh` are forecasts. `directEntry` flags a shortcut to the first corner. |
| `reused`, `expanded` in each search | Cache reuse flag and number of label changes, including invalidations. A state can change more than once. The CSV sums these fields as `repairs` and `expanded`. |
| `minGap`, `marginBreach` | Smallest swept physical separation in metres and whether it fell below 0.16 m. Both versions use this fixed comparison. |
| `minHeadroom`, `belowBufferS` | Minimum of swept gap minus requested separation, and total seconds below that separation. V3 uses 0.16 m throughout, while v4 uses the time-varying margin. |
