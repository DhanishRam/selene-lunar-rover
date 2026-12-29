# Design decisions

| Choice | Reason | Limitation |
|---|---|---|
| MATLAB as the single mission engine | Every controller, dashboard replay and report uses the same tick sequence. | Playback computes a deterministic history in advance. A new live request regenerates it and preserves the playback tick. |
| Independent native Simulink drive | Replay identical motion requests through standard blocks and compare time-aligned states. | The Simulink diagrams cover inverse kinematics and dynamics. The complete autonomy loop executes in MATLAB. |
| Directional Dijkstra | Positive edge weights price a change of orientation in addition to translation. | Search uses a simplified power estimate. Continuous driving also incurs braking and recovery costs. |
| Analytic disc sweep | Detect contact between sample points with a reproducible geometric test. | Obstacles and rover are discs on a plane. There is no wheel-soil contact solver. |
| Registered obstacle panel | Range triggers a scan that returns the connected occupied cells of one panel. | Complete panel geometry is available after first observation. There is no raw lidar reconstruction or occlusion model. |
| Fixed rule as baseline | It needs no trained model and has explicit hysteresis. | Accelerations, wheel asymmetry and intermittent position fixes cannot always resolve equal steady slip. |
| Map-level split | Avoid placing windows from the same terrain in training and evaluation. | The maps come from a common generator with a protected central traverse. The effective number of final environments is eight. |
| Local training | The university installation can fit trees and MATLAB Online presented a sign-in screen. | Browser execution remains unverified. No account or data was uploaded. |
| Serial experiment loop | Atomic per-key saves, reproducible independent sensor streams and low memory use. | A single writer per output folder is assumed. Do not launch concurrent writers to the same split. |

## Engineering history

On practice seeds, excessive confidence in encoders caused valid fixes to be rejected during slip. The selected motion covariance scales with speed and disagreement. The first wall detours left little room for steering, so the observed panel receives an additional one-cell planning margin. A short sustained near-zero rim-speed check prevents the controller announcing arrival while drive rates decay. The final scorer independently checks actual wheel rates. These changes preceded the assigned development, validation and holdout campaigns.

The pilot tested interruption after four records. The next call wrote six and the third wrote none. An uncommitted partial file is never counted. A committed file with an invalid key or unreadable contents raises an error instead of silently receiving a new outcome. Copy the full results folder to restore evidence.

## Version 3

- Retain the original eight-feature log for comparisons. The v3 classifier reads only the five columns of `sensorFeatures`. A separate check looks for a sudden mismatch between measured acceleration and encoder speed while braking. The [model comparison](V3-RESULTS.md) isolates its effect.
- Preserve every assigned run in the [initial](evidence/v3/trials.csv) and [confirmation](evidence/confirmation/trials.csv) comparisons. When a test case informs a fix, it becomes a regression test. Use another map range to measure the revised detector.
- Varied maps expose two barriers cell by cell. Every newly sensed cell updates the planning buffer. The rover still receives registered grid coordinates and an ideal range boundary. Occlusion, raw point-cloud registration and lunar soil mechanics remain outside the model.
- A drive must still stop when it runs out of time. The controller reserves the final 0.5 s for braking and the scorer records a timeout. The [varied study](TERRAIN3.md) includes five such cases.
- Keep the [D* Lite benchmark](PLANNERS.md) separate from the onboard energy search. The benchmark pays for cell entry. Onboard search also tracks incoming direction and predicts energy. Fewer expanded cells did not consistently reduce elapsed time.

## SELENE 5 decisions

The preceding entries describe the historical releases. Version 5 adds separate physical and portable experiments.

| Decision | Evidence and consequence |
|---|---|
| Keep native 5 m statistics separate from the 1 m lattice | Only 9.1% of source samples contain a direct return. Interpolation supplies a continuous planning surface and cannot establish wheel-scale roughness. |
| Lock endpoint assignments | A replacement start would hide how often the survey excludes a route. Keep all 58 no-launch decisions per model. |
| Use different plants for different questions | MATLAB light and six-contact profiles support full mission simulation. Simscape checks contact, load and braking. The models have different energy equations and speed limits. |
| Log rejected and failed trials | The first 50 bench trials captured the drop transient. Keep those rows and the longer revised trial separately. Preserve both DDS starts with the same watchdog threshold. |
| Separate estimated and simulated data | Allow-list vehicle settings and survey fields. Deliver noisy observations to the estimator. Keep the true state for sensor synthesis, plots and offline scoring. |
| Keep the tree frozen | A four-bin synthetic display estimates window frequency by detector and alert. The lookup does not control the rover. No six-contact probability is reported. |
| Local DDS first, Jazzy on Linux | A Mac-only test can exercise actual ROS 2 transport. A separate ROS graph requires its own build and runtime evidence. |
| Preserve the parent | The parent Git metadata was read-only. A local clone at the v4 tag carries the new branch, with no configured remote. |
| Track the first watchdog latch separately from speed | The first loss pilot tripped early and had no nonzero commands. The chassis moved during the initial drop. A terminal command check alone hid this failure. |
| Use one measured duration for both the guard and the log | Sample 50 of the repeat recorded 253.52 ms with no latch. Capturing a single value avoids conflating the decision time with later log generation. |
