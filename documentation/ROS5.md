# SELENE 5 robotics companion

**Two local ROS 2 nodes passed 28 of 30 trials on the first run and 30 of 30 after warm-up.** The first two nominal trials triggered a 250 ms watchdog. MATLAB then repeated the same scenarios after exercising the message paths at zero demand. The deadline stayed fixed. The warmed run also verified 50 commands through rosbag storage and DDS replay.

The [Python/C++ simulation](evidence/v5/ros-offline.csv) passed 30 separate checks in one process. It bypassed ROS 2 transport. The [Linux Jazzy graph](architecture5/ros2.svg) still awaits a multi-process launch, including the C++ ROS wrapper, action server, RViz display, companion bag playback and MATLAB bridge. The local tests use simulated vehicles and support no hardware reliability claim.

The separate [Simscape terrain study](NETWORK5.md) on domain 73 couples an articulated plant to the MATLAB estimator and controller. It uses its own observation packet and deadlines. Its samples are excluded from the 30-trial comparison below.

## Local ROS 2 results in MATLAB

[ROS Toolbox](evidence/v5/inventory.csv) ran two nodes in one MATLAB process on Apple silicon. The [test](../tests/testDds5.m) used localhost and domain 72. A six-wheel reduced plant sent noisy encoder speed and yaw rate on `/selene/test/velocity`. A proportional controller returned forward speed and yaw rate on `/selene/test/cmd_vel`. Both topics carried `geometry_msgs/TwistStamped` with queue depth one. The test drove this loop in steps of 50 simulated ms. One trial contained 50 steps.

| Run | Passed | Returned commands | Median of trial medians | Longest round trip |
|---|---:|---:|---:|---:|
| [Cold](evidence/v5/dds-cold.csv) | 28/30 | 1,325 | 10.59 ms | 319.78 ms |
| [Warmed](evidence/v5/dds.csv) | 30/30 | 1,325 | 9.70 ms | 67.62 ms |

Cold nominal seeds 1 and 2 peaked at 251.83 and 319.78 ms. The first stayed still and the second travelled 0.051 m before parking. The repeat added 40 zero-demand round trips after discovery, before any timed movement. Both runs used the same six conditions and five noise seeds. The repeat demonstrates one successful warmed run. It leaves the exact cause of the startup delays and the risk of future deadline misses unresolved.

Wall timing starts immediately before the observation is sent and ends when MATLAB receives the matching command. It includes dispatch, polling, controller work and the return path. Suppressed commands have no round-trip sample. The table weights each trial median equally. The 250 ms check runs when a response arrives, so it cannot guarantee an independent hardware cutoff during a blocked callback.

### What happened after fault injection

All 30 warmed trials exceeded 0.1 m/s at least once and ended parked at zero speed. Disturbances began at tick 23. Each row covers five seeds. The first zero is the **applied demand**, which can differ from the latest message on the command topic.

| Condition | Returned commands per trial | First zero at or after tick 23 | Passed |
|---|---:|---:|---:|
| Nominal, scheduled braking | 50 | 36 | 5/5 |
| Suppress commands from tick 23 onward | 22 | 27 | 5/5 |
| Backdate commands by 350 ms | 50 | 23 | 5/5 |
| Suppress commands at ticks 23–29 | 43 | 27 | 5/5 |
| Send a nonfinite gyro value | 50 | 23 | 5/5 |
| Backdate observations by 300 ms | 50 | 23 | 5/5 |

The test rejects observation and command ages greater than four ticks. The last good command before a gap arrives at tick 22. Its age at tick 27 reaches five ticks, or 250 simulated ms. This is 200 simulated ms after the first missing request. The stop stays latched for the rest of that trial, even when packets resume. The fault cases deliberately suppress sends or alter the data at the source. They do not estimate spontaneous network loss.

### Command recording and replay

The [archived rosbag2 recording](evidence/v5/command-bag/metadata.yaml) contains the first warmed nominal trial on the command topic only. Its SQLite database holds 50 messages at 50 ms intervals from simulation stamp 5.05 to 7.50 s. MATLAB read all 50 back, checked each twist against its original, assigned fresh timestamps and republished the commands through DDS. The receiving node matched all 50 twist payloads exactly. This checks serialization and delivery. The test does not replay sensors, drive the plant a second time or reproduce original wall timing.

To inspect the archive without publishing messages, run from the repository root in MATLAB with ROS Toolbox.

```matlab
bag = ros2bagreader(fullfile('documentation','evidence','v5','command-bag'));
commands = readMessages(bag);
assert(numel(commands) == 50)
```

To repeat the warmed test, use a free local domain 72. The script writes `results/v5/dds.csv` and creates a fresh bag directory under `results/v5`. The archived cold observations remain available separately.

```matlab
setupSelene()
T = testDds5();
assert(height(T) == 30 && all(T.passed))
```

## Offline Python and C++ simulation

The six-wheel plant, survey processing, noisy measurements, localization, A* tracking, C++ detector and command guard ran in one process. The [trace](evidence/v5/ros-drive.csv) and [browser replay](../docs/selene5.html) cover a separate turn.

All trials below use [PGDA Site01](https://pgda.gsfc.nasa.gov/data/LOLA_5mpp/Site01/Site01_final_adj_5mpp_surf.tif), window 13. Each 1 m grid is interpolated from a 5 m LRO LOLA product. The ground heights come from this survey. Friction, noise, landmark availability and laser walls are experimental assumptions. This is development data from a single geographic patch.

| Assignment | Seeds | Observed response |
|---|---|---|
| Drive from (2,12) to (6,12) m | 5100–5104 | 5/5 stopped within 0.35 m of the target |
| Suppress motion requests at tick 90 | 5100–5104 | 5/5 zero commands after 200 simulated ms |
| Subtract 350 ms from command stamps | 5100–5104 | 5/5 zero commands on first late request |
| Suppress IMU packets | 5100–5104 | 5/5 zero commands after 200 simulated ms |
| Insert invalid range | 5100–5104 | 5/5 zero commands on first invalid scan |
| Set reported charge to 8% | 5100–5104 | 5/5 zero commands on first low reading |

A zero command begins braking. The [offline table](evidence/v5/ros-offline.csv) records speed after another two simulated seconds for faults. All 25 fault runs ended at rest without renewed commands during that interval. The deterministic harness supplies a synchronized synthetic clock, maps lost packets to missing samples and bypasses all middleware. Delay refers to the first zero demand since fault injection. Hardware or transport delays would add to this interval.

The separate [turning route](evidence/v5/ros-route.csv) uses seed 5100. It starts at (2,12), turns toward increasing grid Y at (10,12) and targets (10,15). After 41.05 simulated seconds the rover stopped at (10.023,14.777) m. Over 812 valid estimates, planar position RMSE was 0.02575 m and the largest error was 0.05340 m. The initial nine ticks await the first landmark. There were 220 alert ticks out of 821. Those alerts have no independent classification labels. They cannot establish precision or recall.

Each trace row contains the [physical state](PHYSICS5.md), simulated gyro and acceleration, middle-wheel rim speeds in m/s, charge fraction, estimated planar pose, next demand, held detector alarm, guard reason and 31 ranges. Beams run from −90° through +90° in 6° increments relative to the scanner. A reading of 4 m indicates no nearer return. Empty estimates represent unavailable observations.

### Reproduce without a ROS installation

From the repository root use Python 3.10 or newer, NumPy and a C++17 compiler. The harness builds its test library in a temporary directory. The default output folder is `results/v5`. No archived evidence is overwritten.

```sh
python3 ros2_ws/tests/offline.py
python3 ros2_ws/export_site.py
c++ -std=c++17 -O2 -ffp-contract=off -Iportable ros2_ws/tests/benchmark.cpp -o results/v5/selene5bench
results/v5/selene5bench
```

## Detector agreement and timing

Both the [MATLAB run](evidence/v5/ros-matlab.csv) and the [C++17 run](evidence/v5/ros-cpp.csv) matched the [stored reference](../portable/README.md) across 660 ticks with 132 sampled decisions. Maximum absolute output error was zero in every fixture. A held alert can cover many ticks after a single decision.

| Fixture | Ticks | Decisions | Alert ticks | MATLAB median ns/tick | C++17 median ns/tick |
|---|---:|---:|---:|---:|---:|
| Combined | 220 | 44 | 121 | 2,103.47 | 16.41 |
| Delayed | 220 | 44 | 0 | 2,090.42 | 14.73 |
| Pulse | 220 | 44 | 20 | 2,135.71 | 14.21 |

On Apple silicon the [MATLAB harness](../+v5/rosBenchmark.m) used 11 batches of 25 passes per fixture. Run `v5.rosBenchmark()` from the repository root to regenerate its CSV. The [C++ harness](../ros2_ws/tests/benchmark.cpp) used Apple clang 21 and 11 batches of 2,000 passes. Each harness resets detector state and writes output during timing. Both exclude file access, ROS callbacks, vehicle physics and pose estimation.

MATLAB reported 481 bytes for selected state variables using `whos`. The C++ detector occupied 400 bytes by `sizeof`, with a separate 136-byte command guard. These measures exclude different runtime costs. The timings describe the host and harnesses used here. They cannot establish a microcontroller deadline, total process memory, portable speedup or classification accuracy on lunar terrain. See the [separate labelled simulation](NAV5.md) for the detector trade-offs.

## Why Jazzy on a Linux companion

[MathWorks R2026b ROS requirements](https://www.mathworks.com/help/ros/gs/ros-system-requirements.html) recommend Jazzy Jalisco and list macOS 26 or 15 for Apple silicon, with Python 3.10 or 3.11 for the indicated build and setup workflows. This host reports macOS 27.2.1 and Python 3.13.5. [ROS REP 2000](https://github.com/ros-infrastructure/rep/blob/master/rep-2000.rst#jazzy-jalisco-may-2024---may-2029) lists Ubuntu 24.04 arm64 and amd64 as Tier 1 for Jazzy. A provisioned Ubuntu 24.04 arm64 VM or a separate Linux workstation is the target. The companion uses the operating system's ROS Python. The MATLAB-side Python constraints concern the MATLAB integration.

### Build and launch on the companion

Use a machine provisioned with Jazzy, colcon, ament CMake and Python support, C++17, NumPy, Nav2 messages, tf2 ROS Python bindings, robot_state_publisher, standard ROS interfaces and rosbag2. RViz2 is optional. The [CI workflow](../.github/workflows/ros5.yml) lists dependencies for a disposable runner. Keep the workspace inside the checkout so CMake can reuse the detector headers and the physical model.

```bash
source /opt/ros/jazzy/setup.bash
python3 ros2_ws/export_site.py
cd ros2_ws
colcon build --event-handlers console_direct+
source install/setup.bash
cd ..
export ROS_DOMAIN_ID=42
ros2 launch selene_ros selene.launch.py dem:="$PWD/results/v5/ros/Site01-13.csv" rviz:=true
```

Omit `dem` for a synthetic level scene with a rectangular barrier. The export creates a companion `.mask` file marking excluded cells. Both files travel together. The map stores 1 m square cells with the lower-left corner of cell (0,0) at (−0.5,−0.5) m. The default start is (2,12) m with initial yaw zero. Launch arguments include `start_x`, `start_y`, `speed`, `seed`, `simulator`, `fault` and `rviz`. Keep one clock publisher per isolated simulation domain.

In another shell from the repository root, source both environments and select the same domain. The action accepts integer x and y in the map frame and ignores terminal orientation. It supports one goal at a time, cancellation and progress feedback.

```bash
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=42
ros2 action send_goal /selene/navigate nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: 10.0, y: 15.0}, orientation: {w: 1.0}}}}' --feedback
```

Use a separate terminal during a run to inject a dropout or to latch the stop. The stop service returns an acknowledgement and invalidates the old request. Releasing it with `data: false` allows the next valid demand to move the rover. Cancel a pending action first if it must stay idle.

```bash
ros2 service call /selene/drop_imu std_srvs/srv/SetBool '{data: true}'
ros2 service call /selene/estop std_srvs/srv/SetBool '{data: true}'
```

### Planned Linux acceptance and bag playback

Run `bash ros2_ws/tests/campaign.sh 1` in a provisioned, isolated Ubuntu environment for one seed with six scenarios. The default command `bash ros2_ws/tests/campaign.sh` requests all 30 launches with fresh processes in local-only domains 41–70. It exits on failure and leaves per-run logs and passed-case JSON in a new directory beneath `results/v5`. Each live test waits for an accepted action and observed motion before any fault, checks sustained braking demands or arrival, and verifies the stop latch. Timing fields measure the observer's service round-trip and the time to first received zero after issuing the fault request. Neither interval isolates DDS transport. A live DDS trace is needed for that measurement.

Record using `bash ros2_ws/bag.sh record results/v5/bag-demo` on the simulation domain. Stop the recording and the active launch before playback. In a separate unused simulation domain, set `ROS_DOMAIN_ID` and run `bash ros2_ws/bag.sh play results/v5/bag-demo`. Use the recorded clock. Motion requests and actuator commands are remapped to `/replay` during playback. Keep replay isolated from actuators.

## Planned Jazzy nodes and data flow

[![The simulator publishes sensors and a terrain map. The estimator supplies odometry to the mission tracker. The C++ supervisor checks each request before it can reach the plant.](architecture5/ros2.png)](architecture5/ros2.svg)

The following interfaces describe the Linux companion. Its domain, nodes and topics are separate from the two-node MATLAB test above.

All short topic names below live under `/selene/`. A leading slash denotes an absolute name. Stamped sensor packets use acquisition time. Commands are forward velocity in m/s and yaw rate in rad/s.

| Topics | Message types | Delivery |
|---|---|---|
| imu, scan, battery_state, landmark | sensor_msgs/Imu, LaserScan, BatteryState and geometry_msgs/PoseStamped | Best effort, depth 5 |
| joint_states | sensor_msgs/JointState | Reliable, depth 10 |
| odom, estimated_pose | nav_msgs/Odometry, geometry_msgs/PoseStamped | Reliable, depth 5 |
| terrain_map, planned_path | nav_msgs/OccupancyGrid and Path | Reliable, transient local, depth 1 |
| request, cmd_vel | geometry_msgs/TwistStamped | Reliable, depth 1 |
| safety_status, slip_status | std_msgs/String and Bool | Reliable, depth 5 |
| mission_status | std_msgs/String | Reliable, transient local, depth 1 |
| /diagnostics, /clock | diagnostic_msgs/DiagnosticArray, rosgraph_msgs/Clock | Reliable publishers |
| /tf, /tf_static | tf2_msgs/TFMessage | tf2 defaults |

The companion's estimator integrates the middle encoders and gyro and blends a noisy synthetic position fix at 2 Hz. It assumes a known initial heading. The guard matches encoder and IMU timestamps exactly, resets detector history on missing ticks and calls the existing guarded detector with the missing-EKF-correction flag. A slip alert caps forward motion at 0.12 m/s. The A* planner uses a grade-weighted, four-connected survey. The laser casts against excluded cells in the horizontal plane. Arrival needs five low-speed estimates below 0.02 m/s within 0.35 m after the final waypoint. The companion has its own simplified estimator and planner. The timestamp-replay EKF and incremental MATLAB planner remain separate.

A steady timer checks both steady-time freshness and simulation stamps. The supervisor withholds motion when decisions or motion observations exceed 200 ms, scan or battery age exceeds 250 ms, wall age exceeds 300 ms, charge reaches 10%, or a range falls below 0.60 m. The plant separately discards commands older than 200 simulated ms or 250 wall ms. Protective conditions clear when valid data returns. An operator stop stays latched. Reinitialize the nodes after clock reversal. No stability guarantee follows from these simulation thresholds.

The [URDF](../ros2_ws/src/selene_ros/urdf/selene.urdf) and [generator](../ros2_ws/robot.py) share a 27.2 kg design with the six-wheel model. Its tree runs from map to base_link, through two rockers, two bogies and six hubs to the wheels. Four corner hubs steer. Fixed frames carry IMU, laser and landmark measurements. The estimator broadcasts a planar chassis pose 0.34 m above the map for RViz. The wheel and suspension angles follow joint observations. Collision primitives approximate the assemblies. Link interference, compliance and full 3-D body orientation in RViz are unresolved.

### MATLAB interfaces to the Linux companion

With a supported installation and a reachable companion on domain 42, run the following from MATLAB. A fresh named diagnostic heartbeat determines supervisor health. Subscription values are asynchronous and may initially be empty.

```matlab
b = v5.rosBridge(42);
pause(2);
state = b.read();
disp(state.supervisorAlive)
% b.stop() sends a latched emergency stop and checks its acknowledgement.
```

An alternate adapter, `p = v5.rosPlant(map,42)`, is for externally stepped plant experiments. Launch the companion with `simulator:=false` so it accepts the external clock. Use a map from `v5.lunarTerrain()`. At 20 Hz supply `u = p.step(z)` and apply the resulting velocity and yaw-rate demand on the next interval. Provide measured data only.

| Sensor bus field | Expected value |
|---|---|
| imu | Yaw rate, longitudinal and lateral accelerations, or empty for an outage |
| names, position, velocity | Matching joint names, angles in rad and rates in rad/s in URDF order or any consistent order |
| charge | Measured fraction between 0 and 1 |
| ranges | 31 horizontal ranges in m using the beam convention above |
| fix | Noisy horizontal position in m, empty between observations |

The adapter supplies the clock, survey, observations and a validity gate for returned commands. The external plant must supply sensors and integrate the received commands. The local DDS test above does not exercise this external-plant adapter. The external map costs use native survey slopes. The Python companion also checks interpolated grid gradients as a conservative second exclusion.

References include MathWorks [ROS 2 node](https://www.mathworks.com/help/ros/ref/ros2node.html), [subscriber QoS](https://www.mathworks.com/help/ros/ref/ros2subscriber.html) and [service client](https://www.mathworks.com/help/ros/ref/ros2svcclient.html) documentation, the [Nav2 Jazzy action schema](https://github.com/ros-navigation/navigation2/blob/jazzy/nav2_msgs/action/NavigateToPose.action) and [ament Python packaging](https://index.ros.org/p/ament_cmake_python/).
