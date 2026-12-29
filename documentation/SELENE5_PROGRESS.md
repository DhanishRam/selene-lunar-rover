# SELENE 5 engineering log

## Baseline

SELENE 5.0 builds on v4.0.0. The earlier reports and comparison data are included for reproducibility.

- Verified the v4 evidence using tools/audit_v4.py. The stored v4 rows contain 600 fresh and 144 regression arrivals. The four portable CTest checks passed on Apple clang 21.
- Apple M3, 8 cores, 16 GB RAM, approximately 91 GiB free at start. MATLAB R2026b is present. Both batch and no-JVM starts failed during Qt CPU feature detection. Desktop validation appears below.
- The initial workstreams covered terrain ingestion, rover dynamics, middleware, dashboard, trials and release materials. No physical or flight validation is claimed.

## 29 December

Desktop MATLAB R2026b Update 3 on Apple silicon confirmed all three via ver and license test. Mapping and Image Processing are optional and absent. MATLAB desktop works. The restricted batch launcher fails at Qt CPU detection.

The clone contains the NASA windows, survey quality layers, 1 m map generation, Dijkstra/A*/incremental comparisons, ROS 2 Jazzy source and offline tests, six-contact plant and model builders. The MATLAB desktop supplied the native regression results. Separate portable study completed 1,350 assignments. Preserve all no-launch records. No controller changes are permitted in response to held-out sites.

## Desktop validation

All 88 original MATLAB checks passed. Both v3 and v4 suites included UI checks. Native v5 terrain, paired comparisons, faults and the six-wheel simulation completed. Each plant admitted and completed 42 of 100 real-elevation assignments. Both refused the same 58 launches. Preserve the 4 v5 tilt stops on the matched synthetic study. Details and denominators are in [NATIVE5](NATIVE5.md).

The Simulink command block now holds its final sample. The 20 Hz loop passed against archived trajectories. Simscape generated a two-second floating rover model and all shafts turned. The first 50 instrumented trials failed during initial contact settling. The revised 50 trials and 5 solver checks passed. See [BENCH5](BENCH5.md).

The ROS Toolbox cold run passed 28/30. Two valid drives tripped the wall watchdog. A warm-up using zero inputs preceded the 30/30 repeat and 50-message bag verification. Linux Jazzy remains separate. The MATLAB UI ran on a lunar obstacle scenario, through three camera modes, a refused launch and a synthetic light replay. The calibration display uses 48 additional synthetic training runs and 24 independent checks, and stays unavailable on six-contact runs. The integrated grid and transport experiment is tracked separately.

## Integrated terrain bench

A local grid model on domain 73 linked Simscape, noisy sensor packets, the estimator, a 1 m energy plan and drive commands. The first nominal segment ended 8.71 cm from target with 1.12 cm/s residual motion. The first attempt to rerun retained a callback through the open model. Clearing the callback explicitly made consecutive loads work. The replacement model now has its own scratch filename.

The first loss attempt latched on a 702 ms initial exchange before the fault was due. Preserve it as an early stop. All non-timing fields of the nominal repeat matched the first run, but the recorded time on one exchange exceeded the cutoff without tripping it. The controller measured time before the logger. Keep the recordings and check the corrected single timestamp against both. The [follow-up design](GRID-PROTOCOL5.md) was committed before running the fifty development cases. Neither these cases nor the pilot enter the original mission comparison.

## Local release verification

- All 50 short Simscape grid assignments finished. The first session stopped on sample 30 of case 34. Rechecked the previous 33, including three failures. Reused those unchanged and repeated the incomplete case on the same seed. The release [watchdog](../+v5/gridGuard.m) uses one timer sample for the decision and the log. Its boundary and replay tests passed. Cases 34–50 use this instrumentation.
- The [independent audit](../tests/testGrid5.py) rescored 9,050 sensor samples. 22/25 normal runs and 25/25 completed loss runs passed. Median travel after the latch was 7.71 cm. The separate [live controls test](../tests/testControls5.m) passed, and the ordinary dashboard test passed again after the pause clock change.
- [Verification](VERIFICATION5.md) gives the test results, limitations and rerun instructions. The next external checks are an Ubuntu 24.04 Jazzy launch, an independent full-file elevation download, native video playback and browser layout review. Keep source data and outputs separate.

The extracted archive passed Python, C++ and replay checks plus eight desktop MATLAB groups. Clean extraction exposed a name collision between the regenerated Simulink feedback model and the stored diagram. The builder now uses `selene5PhysicalLoopRun` and the test checks the loaded file path. The packaged diagram remains `selene5PhysicalLoop.slx`. Use `python3 packageReleases.py` from a clean Git clone to recreate the local ZIP, checksum and standalone HTML.

## Engineering follow-up · 29 December

- Committed the [cost and speed protocol](FACTORIAL5.md) before evaluating the 200 new synthetic maps. Of 800 assignments, 755 arrived, 44 refused launch and one stopped at the deadline. The 188 complete maps show that the speed cap explains most of the energy increase. No held-out lunar window or controller parameter changed.
- Replayed 50 Multibody commands across five planar configurations and two integration steps. The [braking discrepancy](CONTACTSTUDY5.md) is sensitive to the disk velocity scale. The best matching model still underestimates travel for 26 commands.
- Evaluated the [six-contact wheel-spin model](SLIPSTUDY5.md) with disjoint training, validation and test drives. A subsequent comparison with corrected velocity used a further 96 fresh drives. Two complete rebuilds produced identical evidence. [C++ replay](SPIN5.md) matched 2,880 decisions. The MATLAB desktop check did not return a confirmed result, and batch startup again failed at Qt CPU detection.
- Fixed [stop recovery and stale packet handling](ROSREVIEW5.md) in the companion. Exercised all 802 moving commands against attempted same-stamp replay. These checks ran offline.
- Expanded the report to 13 pages. Rendered and inspected the added pages. The initial follow-up ZIP passed 63 Python tests plus four audit tests, five CTest checks, 30 offline trials and all 821 replay samples. The upload snapshot uses a project label in four SLX metadata files and preserves the original diagrams and history in the development clone.
