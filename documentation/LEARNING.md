# SELENE 2.0 · Slip detector in the control loop

Historical results from eight new maps and 200 paired scenarios. See the [current v3 project](../README.md) for the follow-up study.

**Both detectors reached the goal in 200 of 200 scenarios. The v2 tree missed every slip episode in the 40 slip-only drives.** The original study compared arrivals, travel time and battery charge. A later replay checked when the rover raised each alert.

## What the replay revealed

The [400 original drive summaries](evidence/legacy/v2/summary.csv) record whether slip occurred and how many alerts began. Filter on `condition = slip` and `policy = tree`. All 40 drives had a slip label, yet **39 of 40 had no alert at all**.

The remaining drive, `P2-M43-F2-R1-tree`, had labelled slip from 7.00 to 17.50 s. The [scoring protocol](PROTOCOL.md) allowed an alert through 18.00 s. The tree first raised its alarm at 42.25 s, so that drive also counted as a miss.

| Detector in the slip-only drives | Arrivals | Drives with no alert | Missed episodes | False alarm starts |
|---|---:|---:|---:|---:|
| Fixed rule | 40 / 40 | 0 | 0 / 40 | 45 |
| V2 tree | 40 / 40 | 39 | 40 / 40 | 1 |

These counts come from replaying the original 80 slip-only assignments. The stored summaries and events matched the replays. Each drive contained one labelled episode. The other four conditions are excluded from this table.

## Original paired comparison

Across five conditions and five repetitions on each of eight maps, both detectors finished all 200 paired scenarios. There were no collisions, unsafe restarts, fallback activations, controlled aborts or timeouts. The original promotion rule required higher completion, so the fixed rule remained the default.

| Mean across 200 paired successes | Fixed rule | V2 tree | Tree minus rule |
|---|---:|---:|---:|
| Travel time | 54.2895 s | 50.7810 s | −3.5085 s |
| Final charge | 58.604% | 60.229% | +1.626 percentage points |

The [paired results](evidence/legacy/v2/pairs.csv) show 119 faster drives for the tree, 80 ties and one slower drive. All eight map-level average time differences favoured the tree. The mean time savings were 9.005 s during slip, 7.683 s during combined faults and under 0.35 s in each other condition. The [study summary](evidence/legacy/v2/pairedSummary.csv) retains the unrounded means and promotion decision.

A slip alert slows the rover. Missing an episode can therefore shorten the drive. The time savings alone cannot establish better detection.

## Why validation looked different

MATLAB R2026b fitted a binary classification tree with Statistics and Machine Learning Toolbox. Development traces from controller C supplied 128,772 windows on 24 maps. Candidate selection used 43,096 windows on eight separate validation maps. The original final maps and the eight new comparison maps were held out.

The detector sampled up to the last half-second every 0.25 s. Inputs were mean absolute wheel-centre speed, mean commanded rim speed, mean absolute acceleration, mean absolute yaw disagreement, elapsed time since a fix, latest signed correction rate, a missing-fix indicator and wheel speed change minus integrated acceleration. Missing corrections used zero plus the indicator. The offline target required at least 20% lost travel while moving faster than 0.15 m/s. No fault code, map identifier or true pose entered the feature vector.

The [four candidate trees](evidence/legacy/v2/detection.csv) had split limits of 4, 8, 16 and 32 with at least 35 observations per leaf. Selection prioritised missed episodes, then false alarm rate, then mean delay. The chosen tree had seven nodes and used yaw disagreement, wheel speed and command speed. Its portable predictions matched MATLAB's native classifier across all 43,096 validation windows.

| Detector on the same 179.57 minutes of recorded validation data | Missed episodes | False alarm starts | False alarms/min | Mean delay |
|---|---:|---:|---:|---:|
| Fixed rule | 0 / 120 | 135 | 0.752 | 0.004 s |
| V2 tree | 0 / 120 | 7 | 0.039 | 0.179 s |

Both detectors saw recordings made under the fixed rule. An alarm already active at episode onset counted as zero delay. A new alarm could match through 0.5 s after the final labelled window, ending before the next episode. One physical patch could generate several episodes.

The tree's only positive leaf requires commanded rim speed below about 0.7165 m/s. In the recorded drives the fixed rule could already have slowed the rover. When the tree controlled its own slowdown, it could remain above that threshold throughout a slip episode. This feedback helps explain how the tree detected every recorded validation episode yet missed all 40 slip-only episodes in its own drives.

## Reproduce the slip-only comparison

Run this from the repository root in MATLAB. It loads the [original v2 tree](../tests/fixtures/v2/slipTree.mat) and reconstructs the assigned drives in memory. No training toolbox or archived checkpoints are needed.

```matlab
setupSelene
saved = load('tests/fixtures/v2/slipTree.mat','model');
M = runList('extension');
M = M(M.condition == "slip",:);
counts = zeros(height(M),5);
for i = 1:height(M)
    q = runMission(missionFor(M(i,:),saved.model));
    s = episodeMetrics(q.label,q.alarm,numel(q.label),0.25);
    counts(i,:) = [strcmp(q.summary.outcome,'success'), q.summary.alerts == 0, ...
                   s.episodes, s.missed, s.falseStarts];
end
totals = [sum(counts(M.policy == "rule",:),1); sum(counts(M.policy == "tree",:),1)];
disp(array2table(totals,'RowNames',{'rule','tree'}, ...
    'VariableNames',{'arrived','silent','episodes','missed','falseStarts'}))
```

Run `runTests(81:88)` for the v2 regression checks. A source checkout includes all 800 development and validation mission assignments for controller C, 64 validation rows spanning all four leaves, and nine probes at and around the three split thresholds. The [fixture builder](../tests/fixtures/rebuildV2.m) regenerates these samples from the full v2 training archive using the native classifier.

With the original archive available, the checks also verify the full validation predictions and audit the 400 extension records. To refit separately with Statistics and Machine Learning Toolbox, run `setupSelene` followed by `[model,scores,parity] = fitPortable('results/training/windows.mat',tempname);`. Compare the new predictions with the archived validation output before using a replacement model. The full distribution also included a standalone training bundle. Fitting was verified locally, and MATLAB Online execution remains unverified.
