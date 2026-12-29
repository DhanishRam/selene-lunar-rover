# What happens when the drive commands stop?

The integrated test connects NASA elevation samples, a floating six-wheel Simscape Multibody rover, simulated sensors, two local ROS 2 nodes, a pose estimator and steering control. A one-metre target makes it possible to inspect every sensor packet and every change of command. The longer navigation comparisons use [different plants](NATIVE5.md).

## The one-metre pilot

On Connecting Ridge window 13, the rover started at (2,12) and aimed at (3,12) m. The original nominal run and its repeat produced identical logged physical states, estimator outputs and commands at all 181 samples. Each ended **8.71 cm from the target**, still moving at **1.12 cm/s**. The largest speed over the final 0.4 s was 1.45 cm/s. This satisfies the chosen 2.5 cm/s tolerance, but the rover was still creeping downhill.

| Pilot | Sim wall time | Median / peak exchange time | First watchdog latch | Observation |
|---|---:|---:|---:|---|
| [Nominal](evidence/v5/network.csv) | 5.566 s | 9.48 / 26.16 ms | None | 18 landmark updates, 4.49 cm pose RMSE, 0.02039 Wh estimated |
| [Dropout attempt](evidence/v5/network-early.csv) | 20.107 s | 17.89 / 702.00 ms | 1 | No nonzero requests reached the plant. The planned loss from sample 48 could not be isolated. |
| [Nominal repeat](evidence/v5/network-repeat.csv) | 25.485 s | 20.23 / 253.52 ms | None | Sample 50 exposed a difference between the watchdog timing and the logged timing. |

Wall times cover the MATLAB simulation call, including model compilation and ROS callbacks. They exclude model assembly, discovery and warm-up. The first run took about 136 s from group start through setup and simulation. The repeat took about 247 s. The dropped-command timing summary counts only the first 47 messages with replies. The early peak chassis speed of 0.169 m/s came from settling on a sloped surface with zero demand. The original test checked for eventual zero commands and passed this run. That check was insufficient. The revised test requires the guard to first latch exactly on sample 52.

The original implementation read the timer when checking the reply and again while writing the log. Sample 50 of the repeat logged 253.52 ms while the earlier check did not trip. The earlier value was not saved. The release uses the same elapsed time for [the decision](../+v5/gridGuard.m) and the record. [The regression](../tests/testGridGuard5.m) replays these logged timings as a counterfactual. The original traces remain unchanged.

## Five-slope results

Each of five development windows received five paired sensor seeds. Each run lasted nine simulated seconds. The summary comes from [50 scored cases](evidence/v5/grid.csv) and [9,050 samples](evidence/v5/segments/). Recompute it with `python3 tools/segments5.py`. The [independent audit](../tests/testGrid5.py) also checks energy from the six torque and speed signals.

| Condition | All checks | Guard | Position | Speed | Median end cm/s | Worst final 0.4 s cm/s |
|---|---:|---:|---:|---:|---:|---:|
| Normal | 22/25 | 22/25 | 24/25 | 25/25 | 0.69 | 1.68 |
| Lost | 25/25 | 25/25 | 25/25 | 25/25 | 0.34 | 1.91 |

Position requires an endpoint within 35 cm of the target for nominal runs and x below 2.8 m for command loss. The motion check requires a peak above 6 cm/s and every speed in the final 0.4 s below 2.5 cm/s. A speed peak can also come from initial suspension settling.

| Window | Nominal passes | Loss passes | Median nominal error (cm) | Median travel from sample 52 to end after loss (cm) |
|---|---:|---:|---:|---:|
| Ridge 7 | 4/5 | 5/5 | 22.79 | 11.11 |
| Ridge 13 | 5/5 | 5/5 | 13.97 | 7.90 |
| Ridge 18 | 3/5 | 5/5 | 19.98 | 7.25 |
| Ridge 20 | 5/5 | 5/5 | 18.38 | 7.48 |
| Shackleton 23 | 5/5 | 5/5 | 25.18 | 7.19 |

All 25 loss cases were moving faster than 6 cm/s at the first missing command. Median speed at the latch was 20.85 cm/s. The subsequent median horizontal travel was 7.71 cm, including any sideways drift, reversal or creep. Travel sums the distances between successive sampled positions.

The simulations took 320.5 s in total, excluding setup and export. The median ratio of simulated time to wall time was 1.28. The median of the 50 per-drive exchange medians was 12.65 ms. The longest logged exchange with a reply was 699.66 ms. Every logged exchange above 250 ms in this panel had a corresponding latch.

Three nominal cases missed the deadline. Case 9 tripped at startup. Cases 21 and 29 tripped at samples 141 and 119 after already approaching the target. All three count as failures, including the two within the position threshold.

## Signal path and assumptions

1. [The runner](../runNetwork5.m) makes a scratch copy of the [level bench](../models/v5/selene5LunarBench.slx). It substitutes a [Grid Surface](https://www.mathworks.com/help/sm/ref/gridsurface.html) for the plane and a [Point Cloud](https://www.mathworks.com/help/sm/ref/pointcloud.html) of 32 points on each 0.14 m wheel rim for each disk. In the pilot, elevation is relative to the launch centre and lowered 45 mm for initial clearance. The coordinate vectors are −2 through 34 and −12 through 12 m. A transpose registers MATLAB image rows with the surface's second coordinate. The elevation grid uses 1 m interpolation of [5 m LRO/LOLA data](LUNAR5.md).
2. A 27.2 kg floating chassis, six torque-limited motors, compliant suspension and four steering servos interact under 1.62 m/s². Normal stiffness is 8,000 N/m, damping 85 N·s/m, transition width 1 mm, static and dynamic friction coefficients 0.60 and 0.45, and critical speed 0.025 m/s. These are numerical contact assumptions. Point spacing, friction smoothing and the drop transient can affect the measured creep. The variable-step solver has maximum step 3 ms and relative tolerance 0.00005.
3. The sensor adapter synthesises noisy middle-wheel rim speeds, yaw rate with 0.002 rad/s bias, forward acceleration, landmark index, range and bearing, forward clearance and remaining energy. Two tilt readings and a 31-beam scan complete the packet. Landmark observations arrive every tenth sample. The grid exercise uses a current fix timestamp. The [delayed-fix tests](../tests/testDrive5.m) exercise the separate mission engine. Energy integrates 8 W hotel load plus positive shaft power divided by 0.78 at 20 Hz. This omits steering power, electrical transients and regeneration.
4. [Two ROS Toolbox nodes](../+v5/feedbackBus.m) in one MATLAB process use localhost domain 73, depth one. The rover publishes a 43-element `std_msgs/Float64MultiArray` on `/selene/grid/observations`. The first number is the sample ID. The remaining 42 are the measurements above. Ground-truth pose is retained only for sensor synthesis and scoring. Navigation uses the survey, launch point, extended Kalman filter, directional energy plan and measured tilt and range checks. The initial route covers one grid edge. This exercise does not demonstrate dynamic replanning or learned slip recovery.
5. The control node replies on `/selene/grid/cmd_vel` with a `geometry_msgs/TwistStamped` in the base frame. The stamp encodes the sample ID in 50 ms units. Sample 1 is logged at simulation time zero. The first 13 demands and all demands after sample 149 are zero. The [Simulink block](../models/v5/seleneBus5.m) holds each new reference for the next 50 ms interval. The steering calculation uses projected wheel velocities and four corner angles.
6. During deliberate loss the controller still computes demands but suppresses sends from sample 48. Sample 47 is the last valid reply. Its age reaches five ticks at sample 52, 250 simulated ms after the last valid command and 200 ms after the first missing one. The latch holds the output at zero. A returned command also faces a 250 ms wall deadline. An unexpected 1.5 s receive timeout raises a harness error. The synchronous callback cannot replace an independent hardware cutoff.

## Run interruption and timing correction

The first session completed 33 cases. [Case 34 timed out](evidence/v5/grid-interruptions.csv) on sample 30. No complete trace was available for that attempt. The 33 previous results were independently rescored and retained, including failures. The resumed session repeated the interrupted assignment with its original seed. No replacement terrain or seed was introduced. A time limit breach has therefore occurred in addition to the failed completed rows.

Cases 1–33 used the two timer reads described above. Cases 34–50 use the [single sampled duration](../+v5/gridGuard.m) with the same 250 ms limit. The latter changes timing instrumentation and checks the frame before sampling. The [boundary and replay checks](evidence/v5/check-guard.csv) passed in desktop MATLAB. Compare timing across these two runs cautiously. Restarting the ROS nodes also changed their warm-up history. The follow-up uses 25 zero packets and ten stationary estimator steps before resetting state for the recorded tests.

## Reproduction

Use `runStudy5("network")` for the pilot, `runStudy5("lost")` for deliberate loss and `runStudy5("grid")` for the [predefined slope series](GRID-PROTOCOL5.md). The scripts populate the nonpersistent callback and record traces in a writable results directory. Opening the generated grid model by itself will not provide a controller. The [Linux Jazzy companion](ROS5.md) is a separate graph with its own topics and runtime requirements.
