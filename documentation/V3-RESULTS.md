# SELENE 3.0 · Why the slip detector changed

The v2 tree received commanded wheel speed. The recovery controller that generated its training data slowed down after an alert. A split near 0.7165 m/s let the learner use the controller’s response as a shortcut for detecting slip. The diagnostic below changed cruise speed while keeping the physical scenario paired.

| Cruise speed | V2 misses | V3 tree plus braking check misses |
|---|---:|---:|
| 0.70 m/s | 0 / 12 | 0 / 12 |
| 0.71 m/s | 0 / 12 | 0 / 12 |
| 0.72 m/s | 12 / 12 | 0 / 12 |
| 0.86 m/s | 12 / 12 | 0 / 12 |

All of those drives reached the goal. These 12 maps were used to diagnose the problem. The [speed diagnostic](evidence/confirmation/diagnostic.csv) is regression evidence. The two evaluations below used separate maps.

## Training

The [collection code](../+v3/training.m) uses controller B, which does not slow in response to a slip alert. Its energy checks can still use alarms. Each of 24 map seeds contributes three randomly drawn speeds and four scenarios per speed. The 288 drives yielded 65,031 windows, including 4,730 positive labels.

Every 0.25 seconds the detector reviews the previous 0.5 seconds. The [five inputs](../+v3/features.m) are relative disagreement between integrated acceleration and encoder speed, yaw disagreement, absolute acceleration, the accepted longitudinal landmark correction rate and a missing-correction bit. The accelerometer integral resets at observed rest. The tree receives no commanded speed, absolute cruise speed, scenario, simulator traction or true position.

The exporter compared each candidate against native MATLAB predictions on every training window. The selected tree has five splits, six leaves and a seven-split limit. It missed zero of 112 episodes and recorded two false starts in 200 validation drives. Its actual splits use relative deficit and correction rate. The [candidate scores](evidence/selection.csv) include every tested limit. The [model](../models/selene-v3.mat) includes numerical nodes, split metadata and a small prediction fixture.

## First comparison and failure

Commit `b7257b6` fixed the learned tree before the first comparison. Each detector drove 480 scenarios on seeds 5001–5012. All arrived. The v2 tree missed 117 of 273 episodes, fixed rules missed four and the v3 tree missed two. The new tree missed two episodes at 0.64 m/s where fixed rules missed none. It failed the [per-speed criterion](V3-PROTOCOL.md).

On seeds 5009 and 5010 the rover entered a low-traction patch immediately before braking for landmark loss. Each missed episode lasted one labelled sample. As the wheels stopped, the mean relative deficit fell below the learned cut. The [onset check](../+v3/onset.m) compares the change in encoder velocity with integrated acceleration over the same tick. The tree and this check share an alarm hold. This is a hybrid detector. No tree weights or split thresholds changed.

[First comparison](evidence/v3/totals.csv) · [Breakdown by speed](evidence/v3/speeds.csv) · [All 1,440 assignments](evidence/v3/trials.csv)

## Confirmation on 12 other maps

Commit `81bb7d7` fixed the combined detector and confirmation protocol before testing on seeds 5201–5212. Each case pairs terrain, wheel asymmetry, speed, noise and condition across four detectors. Each detector controls its own trajectory. An episode is a contiguous group of slip-labelled samples. Matching allows an extra 0.5 seconds, capped at the next episode. A false start is an alarm onset outside a matching interval. Window recall measures actual overlap with positive samples.

| Detector | Missed / 273 | False starts | False starts/min | Mean delay on detected episodes | Window recall |
|---|---:|---:|---:|---:|---:|
| V2 tree | 120 | 127 | 0.272 | 1.191 s | 44.29% |
| Fixed rule | 1 | 349 | 0.722 | 0.039 s | 93.73% |
| V3 tree alone | 1 | 26 | 0.054 | 0.076 s | 99.13% |
| V3 tree + braking check | 0 | 28 | 0.058 | 0.026 s | 99.56% |

The extra check caught one more episode and raised two more false alarms than the tree alone. Its false-start rate was 91.9% lower than the fixed rule. It met the detector criterion at all eight speeds. All four methods arrived 480 times with zero collisions, unsafe restarts or fallback activations. Minimum physical clearance was 0.182 m. The separate completion requirement for changing the default was unmet.

**Where errors remain** — 22 of the 28 false starts came from seed 5202. Combined faults accounted for 24, with the remaining four during obstacle missions. On the 96 slip-only drives it detected all 96 episodes without a false start. Average delay can fall below the 0.25 s sample period because alarms active at episode onset score zero. A missed episode contributes no delay. Both delay and misses matter.

[All 1,920 assignments](evidence/confirmation/trials.csv) · [Totals](evidence/confirmation/totals.csv) · [Speeds](evidence/confirmation/speeds.csv) · [Conditions](evidence/confirmation/conditions.csv)

## Reproduce from a checkout

```matlab
setupSelene
checkEvidence()                                % Audit saved rows and totals
[~,firstPassed] = evaluateV3([],'initial');     % Expected false
[totals,confirmed] = evaluateV3();              % Expected true
disp(totals)
```

The evaluation functions set the wheel ratio, speed, deadline and capacity for every assignment. To replay the specific combined-fault miss in the confirmation, run the paired case directly.

```matlab
setupSelene
f = load('models/selene-v3.mat','model');
rows = v3.evaluate(5204,.64,"combined",["tree","guarded"],f.model);
disp(rows(:,{'policy','outcome','episodes','missed','falseStarts'}))
```

The checkout labels the combination as `tree` in the UI and shows **TREE + GUARD** when active. The comparison CSV uses `tree` for the bare model and `guarded` for the combination. The evaluation command rejects missing models. Interactive missions instead fall back to the fixed rule and expose `q.summary.fallback`.

These maps share a synthetic terrain generator. There are only 12 distinct confirmation environments. The acceleration signal has simulated noise and no persistent accelerometer bias. Long intervals between stops, vibration, wheel sinkage and imperfect obstacle registration need separate experiments. The [varied trials](TERRAIN3.md) stress a different layout and record five timeouts. None of these evaluations validate flight hardware.
