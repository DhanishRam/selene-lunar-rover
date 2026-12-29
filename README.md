# SELENE 5.0 · Lunar rover autonomy

[![MATLAB and portable checks](https://github.com/DhanishRam/selene-lunar-rover/actions/workflows/matlab.yml/badge.svg?branch=main)](https://github.com/DhanishRam/selene-lunar-rover/actions/workflows/matlab.yml) [![ROS 2 Jazzy tests](https://github.com/DhanishRam/selene-lunar-rover/actions/workflows/ros5.yml/badge.svg?branch=main)](https://github.com/DhanishRam/selene-lunar-rover/actions/workflows/ros5.yml)

A six-wheel rover simulation that uses NASA lunar elevation data to decide **whether to launch, when to brake and how to replan**. MATLAB and Simulink run the vehicle models. A ROS 2 companion tests command handling, and a C++17 detector estimates wheel spin from sensor measurements.

[**Watch the 60-second demo**](documentation/selene5-short.mp4) · [**Try the replay without MATLAB**](https://github.com/DhanishRam/selene-lunar-rover/releases/download/v5.0.0/SELENE-v5.0-replay.html) · [**Read the report**](documentation/SELENE5-report.pdf) · [Run the simulation](#run-the-simulation) · [Inspect the evidence](documentation/VERIFICATION5.md)

**First experiment** · Download the HTML replay and open it in a browser. Switch cameras during the turn to compare body motion with wheel travel. To test a launch decision in MATLAB, compare windows 13 and 1 [on the same ridge](#run-the-simulation).

![SELENE's six-wheel suspension crossing synthetic bumps, with measured simulated wheel loads, body roll and support margin at twice recorded speed](documentation/suspension.gif)

*Sixteen simulated seconds on a synthetic bump course, replayed at 2×. The [animation](tools/preview5.py) uses the [recorded wheel angles, loads and body motion](documentation/evidence/v5/physics-drive.csv).*

## When should the rover stay put?

Across 100 assigned routes in four lunar regions, both MATLAB vehicle models reached **42 destinations**. Both rejected the other **58 before moving**. Reporting arrivals only among launched drives would hide more than half the assignments. [Inspect every route and refusal](documentation/NATIVE5.md).

| Engineering question | Measured result | Reproduce |
|---|---|---|
| Does a gentler route help? | On 188 maps with four successful drives each, grade-aware routing reduced peak tilt by 1.48° on average and reduced estimated clearance by 23 mm. | [800 assignments](documentation/FACTORIAL5.md) |
| Does a zero command stop the rover? | In 25 command-loss simulations, median travel after the stop latch was 7.71 cm. Three of 25 nominal drives tripped the watchdog unexpectedly. | [Simscape and ROS 2](documentation/NETWORK5.md) |
| Can a stale command restart motion? | The offline adapter suppressed all 802 motion replays following a stop at the same timestamp. | [Failure cases](documentation/ROSREVIEW5.md) |
| Does the learned detector transfer to C++? | C++ matched all 2,880 Python decisions across 96 held-out synthetic drives. A drift-corrected rule nearly matched the classifier on a separate nominal test. | [Streaming port](documentation/SPIN5.md) · [Baselines](documentation/SLIPSTUDY5.md) |

## Run the simulation

**With MATLAB**, open the repository root as your current folder and run

```matlab
runSelene5()
```

Select **Connecting Ridge → window 13 → obstacle → Launch**. At 13.65 simulated seconds the rover brakes for a new obstruction. Follow the revised path in the overhead view. Switch to window 1 to see a refused launch. [Installation and toolbox requirements](documentation/INSTALL5.md).

**Without MATLAB**, [download the HTML replay](https://github.com/DhanishRam/selene-lunar-rover/releases/download/v5.0.0/SELENE-v5.0-replay.html) and open it in a browser. The same [file](docs/selene5.html) is in the source archive. The player includes three cameras and all 821 samples of a separate 41.05-second turning exercise. No server is required.

![MATLAB Mission Control showing the simulated obstacle response on Connecting Ridge](documentation/mission-control.png)

## Reproduce the measurements

Use Python 3.10+ with NumPy 2 on macOS or Linux. The full checks also require Git, CMake, CTest, a C++17 compiler and Node.js.

```sh
git clone https://github.com/DhanishRam/selene-lunar-rover.git
cd selene-lunar-rover
python3 -m pip install "numpy>=2,<3"
python3 tools/factorial5.py --check
python3 verifyPortable5.py
```

Add `--full` to the last command to regenerate the four-way navigation experiment and 96 wheel-spin drives. The portable suite checks archived MATLAB results. [Native test commands](documentation/INSTALL5.md) rerun the corresponding models.

### Why did a slower rover consume more energy?

The original comparison changed the route and speed together. A second study varied each independently on 200 fresh maps. The speed cap added 10.12 seconds on average. The simulated 8 W background load alone accounts for approximately 22.5 mWh over that extra time, close to the measured 22.45 mWh increase.

![Route comparison and mean energy effects with paired confidence intervals on the 188 complete maps](documentation/evidence/v5/factorial.png)

[Protocol and intervals](documentation/FACTORIAL5.md) · [All outcomes, including 44 refusals and one deadline](documentation/evidence/v5/factorial.csv) · [Analysis code](tools/factorial5.py)

## Inside the system

![Terrain processing, navigation, actuation, feedback and independent scoring](documentation/architecture5/system.svg)

| Component | Implementation | Validation |
|---|---|---|
| Terrain and planning | [Survey](+v5/lunarSurvey.m) · [Directional search](+v4/energyRoute.m) | [NASA data and resolution](documentation/LUNAR5.md) · [Planner comparison](documentation/PLANNERS5.md) |
| State estimation and control | [Delayed-measurement EKF](+v4/estimate.m) · [Guidance](+v5/guidance.m) · [Mission loop](runMission.m) | [Version comparison](documentation/NATIVE5.md) |
| Six-wheel mechanics | [Reduced solver](+v5/roverStep.m) · [Multibody model](models/v5/selene5LunarBench.slx) | [Braking and contact sensitivity](documentation/CONTACTSTUDY5.md) |
| Communications | [ROS 2 workspace](ros2_ws/) · [Command guard](ros2_ws/src/selene_ros/include/guard.hpp) | [DDS and bag replay](documentation/ROS5.md) |
| Wheel-spin detection | [Python training](tools/slipstudy5.py) · [C++ inference](portable/wheel_spin.hpp) | [Held-out predictions](documentation/evidence/v5/slipstudy-predictions.csv) |

## Compare a route

If you reproduce a different launch decision, [open an issue](https://github.com/DhanishRam/selene-lunar-rover/issues) with the region, window, scenario, MATLAB release and first point of disagreement. If you use the simulations in a robotics project or class, consider starring SELENE.

**Scope and attribution.** SELENE is an AI-assisted educational simulation. The 1 m planning grid interpolates 5 m NASA GSFC LRO/LOLA data from Barker et al. Wheel-scale hazards, traction and sensor errors are simulated. No physical rover, regolith or flight validation is claimed. The project is independent of NASA.

[Technical walkthrough](documentation/INTERVIEW5.md) · [Slides](documentation/SELENE5-slides.pdf) · [Engineering log](documentation/SELENE5_PROGRESS.md) · [Contributions](AI_USAGE.md) · [Changelog](CHANGELOG.md)
