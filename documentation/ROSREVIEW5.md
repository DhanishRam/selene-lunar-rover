# SELENE 5 command and sensor checks

**All 802 moving commands in the archived turn stayed suppressed when replayed after a stop at the same timestamp.** The [offline run](evidence/v5/rosreview.txt) also passed ten Python tests, five groups of C++ adapter checks, the guard tests and 30 closed-loop trials. The Python and C++ adapters used local message fixtures. The Linux Jazzy build, DDS transport, action lifecycle and clock-pause experiment still need a live run.

## What the tests caught

| Failure mode | Behaviour now |
|---|---|
| A 10% battery reading becomes approximately 0.10000000149 when widened from float32. Comparing it to a double 0.1 let the rover move. | The guard compares against the transmitted float32 threshold. The test checks both that value and the next representable value above it. |
| Releasing the emergency stop could admit a delayed request created while the stop was active. | Release records the current simulation timestamp. A request must be newer than both the release and the last request. |
| Duplicate actuator packets reset the local receipt deadline. A replay could also replace a zero demand. | An identical duplicate preserves the original receipt time. A conflicting packet at the same timestamp forces zero until a newer valid command arrives. |
| Duplicate odometry could keep the watchdog alive or count repeatedly toward the five-sample arrival criterion. | The mission uses advancing acquisition timestamps and checks the map frame, chassis frame, speed and planar quaternion. |
| A partial scan could remove a close obstacle. Duplicate joint names could give the C++ detector and Python estimator different speeds. | The supervisor requires the specified 31-beam geometry. Both adapters require one entry for each middle encoder and matching array lengths. |
| An invalid timestamp could throw during conversion or a far-future sample could prevent newer valid data from being used. | The adapters check the raw stamp before conversion. They tolerate one tick of queue skew. The supervisor requires simulation time to reach the sample before allowing motion. |

The [C++ checks](../ros2_ws/src/selene_ros/include/contracts.hpp) and [Python checks](../ros2_ws/src/selene_ros/selene_ros/contracts.py) implement the conventions of the [companion simulator and MATLAB adapter](ROS5.md). They assume a 50 ms tick, horizontal motion and a single simulation clock. Restart the graph after a clock reversal. The supervisor's emergency stop is a software control in a simulation.

## Repeat the offline tests

Run from the checkout root with Python 3.10+, NumPy and a C++17 compiler.

```bash
set -e
python3 tests/testRosReview5.py -v
d=$(mktemp -d)
python3 ros2_ws/tests/offline.py --out "$d/ros-offline.csv"
for file in ros-offline.csv ros-drive.csv ros-route.csv
do
    cmp "$d/$file" "documentation/evidence/v5/$file"
done
```

The [Python replay](../tests/testRosReview5.py) reads all 821 demands in [the recorded turn](evidence/v5/ros-drive.csv). It first checks the original velocity and yaw rate. For each moving sample it inserts a zero at 20 ms, replays the old command at 30 ms and checks both axes at 40 ms. This tests actuator decisions with synthetic receipt times. It leaves the original trajectory unchanged.

Separately, the [offline harness](../ros2_ws/tests/offline.py) builds the [C++ adapter checks](../ros2_ws/tests/contracts_test.cpp) and runs the original sensor, controller and plant trials. The three CSVs matched the archived files byte for byte on the recorded host. Floating-point results can vary across platforms.

## Live acceptance on Ubuntu 24.04

After the [Jazzy build and environment setup](ROS5.md#build-and-launch-on-the-companion), run `bash ros2_ws/tests/campaign.sh 1` from the repository root with the simulation domains free. The [workflow](../.github/workflows/ros5.yml) runs one seed across six cases for relevant changes and five seeds on manual dispatch.

The [live observer](../ros2_ws/tests/middleware.py) waits for a valid map, odometry, supervisor status and at least five zero commands before sending the first goal. A nonempty Nav2 behaviour tree is unsupported and rejected. After recording the nominal end position for seed 5100, it requests a return trip with the emergency stop engaged. It checks for blocked turn requests, releases the stop and waits for a fresh turn command.

The simulator's `/selene/pause_simulation` service then holds the plant and its clock. The observer expects repeated zero commands with the same simulation timestamp during the second half of a one-second pause. It cancels the return action while time is frozen, latches the stop again and checks for zero after the clock resumes. The campaign records the probe separately in the nominal JSON under `stop_and_clock_probe`. The pause service exists only in the Python simulator.
