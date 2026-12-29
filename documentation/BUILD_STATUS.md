# SELENE build record

## Version 5.0

See the [engineering review](VERIFICATION5.md), [local work log](SELENE5_PROGRESS.md) and [experiment register](INSTALL5.md). The older records below refer to the software at the time of each release.

## Version 4.0

Local branch `selene-4.0` retains the v3 baseline at `e9bd6ab`. The [comparison plan](V4-PROTOCOL.md) was recorded in `1b92402`. A clean export at `fc8a8f4` ran the v4 controller on 100 reserved maps. The shared engine reproduced the earlier controller’s baseline CSVs. [Results and limitations](V4-RESULTS.md) separate the 24 regression maps from those 100 maps.

The clean build passed 77 original headless checks, [all 88 original checks](evidence/v4/checks-88.csv) including Simulink and the dashboard, and the separate v3 and v4 suites. The v4 checks include delayed corrections, route cost, clearance, protective stops and UI settings. The original campaign passed `verifyRelease(2)` locally with its full checkpoints. The portable detector matched MATLAB on 838 decisions. See [C++ validation](../portable/README.md) and [build instructions](../CONTRIBUTING.md). Hosted CI remains unverified.

## Version 3.0

Local branch `selene-3.0` on MATLAB R2026b Update 3, Apple silicon. The new branch preserves the earlier studies and starts with a regression for the v2 speed cutoff. The first v3 detector missed two episodes just before rest. The revised detector adds a measured acceleration check and was tested on a new set of 12 maps. [Detector results](V3-RESULTS.md) and [varied traverses](TERRAIN3.md) retain both failures and follow-up measurements.

The version 3 source export passed [77 headless tests](evidence/checks-77.csv) with base MATLAB and [88 original checks](evidence/checks-88.csv) including the nine Simulink comparisons and dashboard callbacks. The extra `runV3Tests` suite covers the v3 sensor model, late braking, delayed packets, dropout, multiple scans, D* Lite, saved CSV summaries and UI controls. The 15 protective stop cases passed. The hosted workflow has not run.

The original 3,400 assignments were audited and replayed locally. Every saved summary and event sequence matched, as did the full trace where present. `checkSnapshot` separately identifies the legacy loop after its historical compatibility changes and the reviewed v3 loop. The archived snapshots remain intact. New checks in `tests/checkEvidence.m` recompute v3 tables independently of the archived campaigns.

A clean export of `0b54f0f` reproduced the shipped tree with `trainV3`. A repeat of `evaluateV3` produced byte-identical trial, diagnostic, speed, condition and total CSVs. This run included the revised deadline brake. All confirmation drives finished before the reserve became active.

## Earlier build history

The notes below record the original `selene-roadmap` work, including the local distribution layout. The source grid was copied unchanged into data. The original planning kit stays in place.

## Reference and loop integration
Executed setupSelene and referenceRoutes in R2026b. The 70 m path costs 134.911 with terrain weighting. The 96 m alternative costs 108.045 with both search methods. The 72 m partial-wall route costs 114.942. Complete wall gives Inf and [0 0]. Implemented seeded terrain, paired motion estimators, sensor streams, route energy and closed-loop recovery. Initial practice failures led to higher wheel uncertainty under slip, a wider turning buffer by the panel and a sustained stop check. No scored missions used for this calibration.

## Pilot gate
Ran setupSelene; runPilot; safetyCases. All ten practice drives succeeded and 15/15 safety stops passed. Interrupted after 4, resumed 6, then skipped 10 complete records. Pilot MATLAB work 1.014 s, records 1,188,053 bytes, max single returned struct 683,474 bytes. Whole MATLAB process including startup and extra cases 13.68 s, max resident set 766,394,368 bytes per /usr/bin/time -l. Conservative serial projection 345 s for 3,400 plus analysis and setup. Pilot excluded from scoring. Next run development only.

## Development and validation
Engine d61493b with rover e065b22. MATLAB runCampaign('development') saved 1,800 in 34.27 s. A/B/C successes were 240/360/600 of 600. Validation saved 600 in 16.29 s, 80/120/200 of 200. No collisions. 69/69 headless non-model Phase 1 checks passed. Nine Simulink replay results are in DYNAMICS.md. MATLAB Online showed Sign in, no connector or synced drive. Fit locally and supply portable training files. Next gate is the dashboard and full Phase 1 regression before holdout.

## First review
T30 reference fixture now integrates ideal encoder odometry from launch. It matched the nine model results again after the change. A 60 s open-loop arc with initial wheel rates 3 and 5 rad/s, slip .03 and .02, and resistance 8 N gave a 0.0000395 m terminal position difference after halving the step to .025 s. The dashboard uses a native App Designer shell and editable MATLAB console. The run logs contain 128,772 development windows from C. No final data supplied to the training workflow.

## Baseline 1.0
At revision 54da441 the evaluation protocol, code, final manifest and configuration were frozen in results/freeze1/snapshot.mat. The dashboard is independent of campaign scoring. T01–T80 passed in one MATLAB run. The sole final batch saved 600 records in 14.40 s, reaching 3,000 assigned missions. A/B/C scored 80/120/200 arrivals out of 200 each. Replaying 215,610 samples on the final C histories reduced RMSE by 95.37775%. Reference and report plots, nine model comparisons and a 90 s MPEG-4 are included. The primary reporting command is generateReport(1).

## Extension 2.0
The first local export attempt revealed cell-valued node class labels. Explicit conversion to strings and a binary class check fixed the exporter. T82 originally tried to inject wheel slip while the default rover was stationary awaiting a fix. The corrected test injects on a moving nominal drive and confirms both an unchanged past and an altered future. Independent review also identified a dimension mismatch if an operator requested an obstacle exactly as a full wall appeared. The scripted wall now has priority. This branch is unreachable for all assigned keys, which have no manual events. The original Phase 1 source snapshot and records remain intact. checkSnapshot checks that specific one-line difference and excludes the offline fit exporter from Phase 1 compatibility. The Phase 2 exporter is checked against the second snapshot.

Local fitPortable used 128,772 development and 43,096 validation windows. The seven-node model and extension manifest were frozen at 14d63e5. All 400 assigned runs completed in 7.81 s, with 200 dual successes and no completion difference. The fixed rule remains enabled. The university licence was used locally. MATLAB Online required sign-in and remains unverified. The standalone reproduction bundle is results/training/MATLAB-Online.zip.

## Final checks
The updated dashboard caps seeds at 3,303,820 and T65 covers a simultaneous scripted wall and manual obstacle. All 88 checks passed together and all 15 separate protective stop cases passed again. No missing record, collision or unsafe restart was observed in the assigned study. See documentation/REPORT.md and documentation/LEARNING.md for the scope of these results. Use verifyRelease(1) for the baseline archive and verifyRelease(2) for the complete archive. Those commands regenerate reports without adding scored trials. The local branch is selene-roadmap. External distribution remains unapproved.


## Final review and reproducibility
Original runs passed a full configuration structure to navigation. It included simulator metadata, although the navigation code never read the condition, seed or event schedule. An explicit allowlist now removes those fields before navigation. T40 verifies the boundary. The frozen source and saved scores were preserved. checkSnapshot compares the precise projection changes separately from the manual wall case. No threshold, controller equation or final assignment was retuned. auditConfigurations checks every saved configuration against its original assignment, including the absence of manual events.

Both archives were checked by extracting them into separate directories, reopening MATLAB there, recovering the success and abort fixtures, comparing estimator histories, regenerating totals and reading all five video sections. The standalone fitting archive also reproduced the same model and predictions on this Mac. Run the commands in README.md to repeat these checks. The remaining external step is optional execution of the training bundle in an authorised MATLAB Online session.
