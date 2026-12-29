# SELENE 5.0 verification and engineering review

This record separates simulated arrivals, refused launches and protective stops. It includes negative results, model assumptions and checks still awaiting independent execution. Measurements below come from local runs. The [Actions history](https://github.com/DhanishRam/selene-lunar-rover/actions) tracks hosted builds separately.

[Run instructions](INSTALL5.md) · [Report](SELENE5-report.pdf) · [Experiment design](PROTOCOL5.md) · [Source and licence status](LUNAR5.md) · [Technical walkthrough](INTERVIEW5.md)

## GitHub Actions

The [first hosted build](https://github.com/DhanishRam/selene-lunar-rover/actions/runs/52536881542) passed 77 MATLAB smoke checks, five C++ tests, 63 Python tests and four baseline tests. The [Jazzy job](https://github.com/DhanishRam/selene-lunar-rover/actions/runs/52536881654) built both node types and exercised six cases over live ROS 2 middleware on seed 5100. They covered a nominal drive, a lost command, delayed data, IMU loss, a bad scan and low battery. These checks exercise software on a simulated vehicle. The physical models and larger experiments below have separate run records.

## Results at a glance

Each row has its own denominator. The same maps, noise seeds, message paths and recorded observations appear in multiple comparisons. Summing the rows would overstate the evidence.

| Question | Executed result | How to inspect it |
|---|---|---|
| Did the previous release survive? | Desktop MATLAB passed all 88 baseline checks. The independent v4 audit recovered 600/600 fresh and 144/144 regression arrivals from existing records. Minimum fresh clearance was 0.925 m. | [Baseline](evidence/v5/baseline.csv) · [Audit](../tools/audit_v4.py) |
| Can a planner use these elevations? | 100 fixed windows across four south-polar regions. The archive retains 171,600 native sample bytes with checksums. Only 1,304 of 14,300 source cells have a direct laser return. | [Resolution and sample provenance](LUNAR5.md) |
| Did the revised controller help? | Native MATLAB scored 416 assignments. v4 completed 100/100 synthetic assignments and v5 completed 96/100. Two terrain seeds triggered four tilt stops across the two detectors. On common arrivals, v5 used an extra 0.0141 Wh and 6.76 s while reducing position RMSE by 6.3 mm on average. | [Matched comparisons and clustered intervals](NATIVE5.md) |
| How many lunar routes were feasible? | On the same 100 assignments, the MATLAB light and six-contact profiles each drove and completed 42. Each refused 58. Of 50 held-out assignments per profile, 22 were completed. In 16 separate injected faults there were seven arrivals and nine aborts. No native collision or timeout was recorded. | [Light](evidence/v5/matlab-lunar.csv) · [Six contacts](evidence/v5/matlab-contact.csv) · [Faults](evidence/v5/matlab-faults.csv) |
| Does the large campaign confirm an advantage? | The portable harness assigned 1,000 synthetic and 200 lunar cases plus 150 fault cases. Of 1,350 assignments, 1,196 launched, 1,106 arrived and 90 stopped protectively. There were 154 refusals, zero unsafe outcomes and zero timeouts. All accepted lunar paths were straight. On held-out common arrivals the grade policy used 15.3% more energy. | [Independent portable campaign](NAV5.md) |
| Does incremental repair save time? | All three search methods agreed on cost and feasibility over 92 query stages, five passes, 1,380 calls. With a new closure, LPA* expanded 29.5% fewer states than A* but had a median latency of 1,316.7 µs versus 393.4 µs. | [Search benchmark](PLANNERS5.md) |
| Is the detector portable? | MATLAB and C++ agreed on 660 ticks with 132 decision points. On 5,858 overlapping held-out histories, F1 was 0.987 for the fixed deficit rule, 0.933 for the raw tree and 0.916 with guard. Synthetic labels favour the rule. The light-only probability display used 48 training and 24 check assignments. | [Classifier comparison](NAV5.md) · [Calibration](SLIP5.md) · [Timing](ROS5.md) |
| Can the rover hold a slope? | The reduced plant parked in 55/60 stress tests. All five low-grip descents failed. Native equations and Simulink positions were checked against independent Python runs. Agreement is a consistency check between models sharing assumptions. | [Model and residuals](PHYSICS5.md) |
| Did Simscape run? | On a rigid plane the first 50 input combinations failed during the drop transient. With revised timing the same 50 passed. Five finer solves passed. The [50 integrated drives](evidence/v5/grid.csv) cover five short slopes. After one interrupted attempt was retried, 22/25 nominal and 25/25 command-loss cases passed. Median travel after latching was 7.71 cm. A single timestamp replaced two timer reads for cases 34–50 at the same 250 ms cutoff. | [Level plane](BENCH5.md) · [Terrain and DDS](NETWORK5.md) |
| Did ROS 2 carry commands? | The two-node MATLAB test passed 28/30 cold and 30/30 warmed. The cold maximum reached 319.78 ms against a 250 ms watchdog. All 50 recorded command payloads matched on replay. The Python and C++ offline harness ran another 30 cases without ROS middleware. | [Transport and rosbag](ROS5.md) |

## Follow-up evidence

| Question | Executed result | Evidence |
|---|---|---|
| Which change costs energy? | Across 188 common arrivals on 200 fresh maps, the cap cost 22.45 mWh and grade routing saved 5.33 mWh on average. Routing reduced peak tilt by 1.48° but lost 23 mm of estimated clearance. Of 800 assignments, 44 refused launch and one timed out. | [Controls, individual results and intervals](FACTORIAL5.md) |
| Does learning add value beyond velocity correction? | In a new six-contact study, nominal logistic F1 exceeded a fixed detector by 0.195. On further drives, the difference from a tuned corrected rule was 0.008 [−0.021, 0.034] nominal and 0.021 [0.003, 0.042] shifted. The shifted Brier score was worse. | [Whole-drive splits, labels and calibration](SLIPSTUDY5.md) |
| Can a streaming implementation reproduce the fitted model? | C++ matched all 2,880 decisions on 28,800 Python-generated ticks. The short independent fixture includes 600 ticks. The classifier is offline and requires same-tick fixes. | [Streaming implementation and replay](SPIN5.md) |
| Does the contact law matter? | A planar predictor with the disk settings and filter reduced mean absolute braking error against Multibody from 27.17 to 0.79 mm over the same 50 level-plane commands. It still underestimated braking distance in 26 cases. | [Exploratory comparison, sensitivity and impulse check](CONTACTSTUDY5.md) |
| Could stale messages restore motion? | Fixed a 10% float32 battery boundary, command freshness after emergency-stop release, odometry timestamps and sensor checks. All 802 repeated moving demands stayed suppressed in the same-stamp stop test. | [Offline ROS adapter checks](ROSREVIEW5.md) |

## Reproducibility and performance

The [inventory](evidence/v5/inventory.csv) lists ten installed and licensed products of twelve checked. The university licence covered the three additions. Mapping and Image Processing remained optional and absent. The desktop ran MATLAB R2026b Update 3 on an eight-core Apple M3 with 16 GB shared memory. The command-line launch failed during Qt CPU detection. All MATLAB claims here come from desktop execution.

- The [primary portable study](evidence/v5/nav-host.json) took 19.88 s elapsed and 14.57 CPU seconds, averaging 0.733 CPU cores with peak process RSS of 115.1 MiB. This excludes compilation, supplemental cases and output. No isolated peak for MATLAB or the full middleware graph was measured.
- Across launched lunar cases the native median simulated seconds per wall second were 1,082.72 for the light profile and 194.83 for the six-contact profile. Those runs exclude the dashboard. Different speed and braking settings also changed trip duration and energy. Do not attribute the full difference to the solver.
- MATLAB and C++ detector timings describe different host harnesses. The MATLAB state estimate of 481 bytes and the 400-byte C++ object exclude different runtime costs. They cannot predict total memory or deadlines on an embedded target.
- The [dashboard test](../tests/testDashboard5.m) exercised an obstacle response, all three cameras and map layers, timeline seeking, a refused launch and a synthetic replay. The [live controls check](../tests/testControls5.m) also passed pause, resume, emergency braking, replay stop and battery injection via the running UI callbacks. Remote heartbeat display was not exercised. The [screenshot](mission-control.png) is from MATLAB. The offline player and silent films show a separate recorded drive.

The [grid audit](../tests/testGrid5.py) reproduced the preselected sites and scores from 9,050 individual samples. Cases 9, 21 and 29 had unexpected watchdog trips at samples 1, 141 and 119. Their maximum exchange times were 699.66, 271.39 and 287.48 ms. No completed row was replaced. The [timing note](NETWORK5.md) explains the extra interrupted attempt and why a low speed at nine seconds does not establish parking.

## Archive verification

A clean extraction of the updated package passed **63 Python discovery tests**, four additional baseline tests, five compiled CTest checks and the 30-trial offline ROS kernel exercise. The viewer logic exercised all 821 samples in a simulated document. The native report regenerated byte-for-byte from 416 recorded assignments. The package builder also checks the ZIP, required contents, local Markdown links, common sensitive-file patterns and non-metadata contents of each SLX.

The previous v5 extraction passed eight desktop MATLAB groups with the source checkout removed from the search path. Those tests covered terrain, drive, plant, detector, watchdog, Simulink, dashboard and live controls. The Simscape and live ROS 2 campaigns ran in the project checkout. The new MATLAB reference and reopening the four model copies after removing account metadata were attempted separately. The desktop remained busy and the batch launcher failed at Qt CPU detection. These new native checks remain unconfirmed. The C++ result above compares with Python.

## What the review changed

| Problem found | Change | Residual risk |
|---|---|---|
| Simulink requested a value after the final input sample. | Hold the final input and compare all 161 positions with the archived reference. | This tests a scheduled request and a reduced model. |
| Measuring preload during rebound invalidated all 50 level tests. | Delay drive onset to 0.60 s and observe braking for 1.60 s. Retain the failed study and check solver sensitivity. | A rigid surface cannot identify real soil mechanics. |
| Two nominal DDS exchanges breached the limit on cold start. | Run zero-demand warm-up messages and keep the 250 ms cutoff. Measure starts separately. | Warm-up cannot guarantee timely delivery. A blocked callback needs an independent watchdog on real hardware. |
| A retained callback kept the model loaded between trials. | Clear the callback on exit, isolate the grid model and check consecutive runs. | An interrupted MATLAB process can leave a scratch model open. |
| A premature watchdog trip could look like a successful dropout test. | Check the first stop sample and both held commands, then independently rescore complete traces. | A correct demand can still leave chassis motion. |
| The light slip display had no six-contact calibration. | Hide the percentage for unsupported models. Check rates on new synthetic seeds. | The four bins are descriptive and understate alert-bin rates on the check maps. |

## Scope still open

The local repeat download of the complete elevation GeoTIFFs was interrupted. The pinned sample files and manifests were verified separately. MATLAB's full-file importer remains unconfirmed against a fresh download. The host lacks a provisioned Ubuntu Jazzy runtime, so colcon, the ROS C++ wrapper, multi-process actions, companion bag playback, RViz and the external MATLAB bridge were not run. Browser file access was unavailable for visual layout testing. The offline replay had script and rendering checks. Pillow and libavif decoded every film frame. The native Apple framework reported both durations but could not extract sample frames from either v5 video or the older v4 control file. QuickTime access timed out. Native playback remains unconfirmed.
