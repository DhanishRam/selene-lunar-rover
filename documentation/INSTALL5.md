# Run SELENE 5

Choose a writable location for the extracted archive. Open the directory containing `runSelene5.m` as the MATLAB current folder. Earlier versions and independent experiments have their own entry points. Adding every subfolder to the path can shadow project code.

## First flight in simulation

```matlab
runSelene5()
```

Start with **Connecting Ridge**, window **13**, **obstacle**, **Six contacts**, **rule** and **Chase**. Select **Launch**. Look for the registered obstruction, the stop and a repaired path. Change the camera to **Overhead** or **Mast**. Use the map zoom interactions, the layer menu and **Reset view**. **Pause** suspends the local simulation. Select a fault and use **Inject** while running. **STOP** requests braking from the simulated controller and prevents automatic restart. During playback it ends the replay. It does not command any external robot.

Drag the timeline after completion to replay stored states. The rate menu controls target speed, subject to graphics and simulation time. The six-contact view uses simulated wheel angles, terrain support heights, steering and body attitude. In the light model the rigid preview uses the two-shaft drive. The light-only slip percentage is a [synthetic reference](SLIP5.md). The charge range extrapolates distance travelled per Wh above the 10% reserve. It can change dramatically after a short drive or a battery fault. The planner uses its own cost model. The scan fan shows 31 rays, spanning ±90° with a 4 m cap. Plot positions and the solid track are scoring truth. The EKF marker, heading and uncertainty come from the estimator.

For an infeasible route select window 1 at Connecting Ridge. A rejected launch has no frames. For a built-in alternative, select Synthetic and enter seed 6111. Synthetic seeds and NASA window IDs have separate meanings. Map coordinates follow the grid axes, whose directions depend on polar projection.

**Monitor ROS** creates a monitor on ROS domain 42. A supervisor heartbeat must be less than 0.5 seconds old when polled. A missing heartbeat is expected when the companion is absent. The interactive mission runs locally and independently. Never attach simulation nodes to a physical robot.

## Dependencies

| Component | Requirement |
|---|---|
| [Offline player](../docs/selene5.html) | Open the downloaded HTML in a current browser with JavaScript. All samples and code are embedded. |
| Dashboard, mission, checksummed terrain, EKF and frozen detector | MATLAB desktop with Java, tested on R2026b Update 3, Apple M3. Mapping and Image Processing are optional. |
| [Six-contact model](../models/v5/selene5PhysicalLoop.slx) | Simulink, normal mode, project root plus `addpath('models/v5')` |
| [Floating rover](../models/v5/selene5LunarBench.slx) | Simulink, Simscape and Simscape Multibody. The sweep loads the saved model and adds instruments in memory. Close that model before rebuilding. |
| ROS 2 tests | ROS Toolbox for local MATLAB DDS. The full [Jazzy companion](ROS5.md) also needs Linux, ROS 2, colcon and the dependencies listed there. |
| Portable study | Python 3.13.5 and NumPy 2.5.3 were used. A C++17 compiler, CMake and CTest build the separate detector. Optional Matplotlib, Pillow, Swift, ReportLab and video tooling are only for selected media rebuilds. |

`checkSelene5` reports installed products separately from licence tests. A positive licence test alone does not install a product. This Mac had 8 cores, 16 GB unified memory, about 91 GiB free at the initial audit and Apple clang 21. On this machine the restricted command launcher failed during Qt CPU detection. The reported MATLAB runs used the desktop. Local software and machine support for distributed deployment may differ.

## Rerun from MATLAB

```matlab
checkSelene5
verifyBaseline5
verifyV5(["terrain","drive","plant","detector","guard","dashboard","controls"])
testSlip5()
verifyV5(["simulink","multibody","dds"])
runStudy5(["lunar","contact","paired","faults"])
runStudy5("sweep")
```

Run these commands from the extracted project root. `verifyBaseline5` includes the original UI and Simulink checks. The DDS bench uses domain 72. Rebuilding creates isolated models in `results/v5`. Close an open model of the same name before a rebuild. The results directory is scratch space. Study reruns replace the corresponding CSV there, while the archived evidence under `documentation/evidence/v5` remains unchanged. The complete historical calibration can be regenerated with `runStudy5("calibrate")`, which also rewrites the tracked four-row lookup. Use a separate checkout when retraining.

## Simscape and ROS 2 together

Use a free localhost ROS 2 domain 73. Close any open SELENE grid model. Run the [short terrain experiment](NETWORK5.md) with Simulink, Simscape, Simscape Multibody and ROS Toolbox.

```matlab
runStudy5("network")
runStudy5("lost")
runStudy5("grid")
```

The first two commands exercise the same one-metre pilot with and without command loss. The last command runs 50 additional nine-second simulations on five development windows with the same two nodes. It rebuilds the grid bench and records every completed trace in `results/v5/segments` and the summary in `results/v5/grid.csv`. ROS startup can take several minutes. The tests run in normal simulation mode. The generated model relies on a runtime controller callback. Use the script to run it.

If the series is interrupted, preserve `results/v5/grid.csv` and the corresponding segment files together. Use `runStudy5("resumegrid")` to validate the completed assignment order and sample counts before continuing from the next case. Run `python3 tools/segments5.py --source results/v5` to summarize the finished series. Start a new series with `"grid"` only if you intend to replace the scratch results.

## Watching the recordings

The [60-second overview](selene5-short.mp4) and [132-second demo](selene5-demo.mp4) are silent 720p AV1 streams in MP4 at 20 frames/s. Use an AV1-capable player. The [HTML replay](../docs/selene5.html) has independent drawing code, so it needs no video decoder. The films use [the recorded turning exercise](evidence/v5/ros-drive.csv) and separate experimental plots. Rebuild with `python3 tools/film5.py` using NumPy, Pillow 13 with libavif, and the documented fonts. The encoder checks all media bytes and decodes the sequence after writing.

## Portable cross-check

Use a shell with Python 3.10 or later, NumPy 2, Git, CMake, CTest, a C++17 compiler and Node.js on the path. The [verification script](../verifyPortable5.py) runs the tests, rebuilds C++ in a temporary directory, compares the three offline ROS recordings and checks the replay logic. It needs no ROS installation. For the extended run, allow additional time for 896 simulator assignments.

```sh
python3 verifyPortable5.py
python3 verifyPortable5.py --full
```

The second command also writes `results/v5/spin-inputs.csv` for `verifySpin5('results/v5/spin-inputs.csv')` in MATLAB. For a short native check, use `verifySpin5()` with the included fixtures. See the [cross-language study](SPIN5.md), [separate grade and speed effects](FACTORIAL5.md), [wheel-spin model](SLIPSTUDY5.md), [contact comparison](CONTACTSTUDY5.md) and [ROS input checks](ROSREVIEW5.md).

To run the individual checks manually, start with these commands.

```sh
python3 -m unittest discover -s tests -p 'test*.py' -v
python3 tools/audit_v4.py
python3 tools/physics5_validate.py
python3 ros2_ws/tests/offline.py
cmake -S portable -B build
cmake --build build
ctest --test-dir build --output-on-failure
node tools/replay5_check.js
```

The [terrain guide](LUNAR5.md) explains full downloads and validation. [Navigation](NAV5.md), [planner comparisons](PLANNERS5.md), [mechanics](PHYSICS5.md), [instrumentation](BENCH5.md) and [ROS](ROS5.md) give detailed procedures. Regenerate the native results document with `python3 tools/native5.py --source documentation/evidence/v5`. This writes the report in place. Use `python3 packageReleases.py` in a clean Git checkout to build a verified archive from HEAD. Extracted ZIPs contain the working tree and do not include Git history.
