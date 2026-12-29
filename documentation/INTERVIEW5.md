# SELENE 5.0 technical walkthrough

[MATLAB control loop](architecture5/system.svg) · [ROS 2 graph](architecture5/ros2.svg) · [Recorded drive](../docs/selene5.html) · [Experiment design](PROTOCOL5.md)

## Three-minute demonstration

Prepare MATLAB in the repository root. Open the [standalone HTML](../docs/selene5.html) locally in a browser and keep the [native results](NATIVE5.md) nearby. The HTML embeds the recorded data. GitHub's source viewer can show the markup instead of running it.

**0–40 seconds · Follow a turn.** Select **Overhead** and **First fix**. The estimate appears at 0.50 s. Step back one sample with the left arrow to show the gap. Select **Slip alert** at 0.75 s and explain the amber markers. These record detector decisions, with no independent slip labels for this run. Select **Corner** at 29.45 s and switch to **Chase**. Select **Parked** at 40.85 s, then press **End** to reach the last sample at 41.05 s.

**40–65 seconds · Explain the two errors.** The [recording](evidence/v5/ros-drive.csv) follows an 11 m plan to (10, 15) m. The final true position is about 0.224 m from that goal. The planar root mean square error (RMSE) of 0.02575 m compares the estimate with true position across 812 samples. The estimator can be accurate even when the vehicle stops short. This Python/C++ exercise ran in one process.

**65–125 seconds · Run three MATLAB assignments.** The MATLAB route on the same patch has a different destination at (34, 12) m. Start with the light model.

```matlab
setupSelene()
c = selene5Config('Site01',13,'nominal','rule','light');
drive = runMission(c);
disp(drive.summary)

blocked = runMission(selene5Config('Site01',1));
disp(blocked.summary)
assert(strcmp(blocked.summary.outcome,'noLaunch') && isempty(blocked.t))

c.startWh = 0.09;
low = runMission(c);
disp(low.summary)
assert(strcmp(low.summary.outcome,'abort') && ~any(low.commands,'all'))
```

The [recorded first drive](evidence/v5/matlab-lunar.csv) covered 31.74 m in 45.45 simulated seconds and used 0.170 Wh. Window 1 starts on excluded terrain. The last example reuses the window 13 configuration and changes only its starting charge. Point out the difference between rejecting a route and aborting for reserve. See [the regression tests](../tests/testDrive5.m).

**125–180 seconds · Test a claim.** Open the [control loop](architecture5/system.png) and trace one path from noisy measurements to a guarded command. Then open the [braking cases](evidence/v5/physics-runs.csv). At a 0.60 m/s demand, braking travel rose from 0.182 m on level ground to 0.332 m on a 10° descent. End by explaining how you would verify a physical stop using independent ground-speed measurements.

## Engineering questions and answers

### Sensing and estimation

**1. Which inputs actually come from the Moon?** The [LOLA product](LUNAR5.md) supplies elevation and associated survey information. Only 1,304 of 14,300 buffered native cells contain a laser return. The remaining elevations are interpolated. Wheel grip, sensor errors, beacons and injected faults are experimental assumptions.

**2. Does the 1 m map resolve a 0.14 m wheel?** No. [Survey processing](../+v5/lunarSurvey.m) fits planes on 3 × 3 neighbourhoods of a 5 m product. It interpolates gradients, elevation and residual roughness to the planning grid. Unknown terrain, grades of at least 15° and roughness of at least 1 m are excluded. A finer grid adds no observations.

**3. How do you prevent the controller from seeing the answer?** [The input filter](../onboardInputs.m) passes selected configuration and survey fields. The simulator controls traction, fault timing and true pose. The estimator receives measured motion and landmark packets. True position is available for scoring. Inspect both the input filter and its tests before changing any fields.

**4. Why retain previous filter states?** At 20 Hz, a landmark delayed by 100 ms belongs two ticks earlier. The [extended Kalman filter](../+v4/estimate.m) tests the innovation at acquisition time, applies an accepted correction there and replays subsequent motion. The history spans two seconds. Stale, duplicate and out-of-order observations have explicit rejection paths.

**5. How often can the controller see a new hazard?** MATLAB updates motion every 50 ms and refreshes the 31-beam scan every 100 ms. [Guidance](../+v5/guidance.m) requests zero demand if any of the five central rays reads below 0.48 m. At 0.6 m/s, the rover can travel 0.06 m between scans before any processing or braking delay.

### Planning and dynamics

**6. Why include heading in a grid planner?** Two arrivals at one cell may require different turns to reach the next cell. [The MATLAB planner](../+v4/energyRoute.m) stores four incoming directions per cell and repairs costs backwards from the goal. Turn time consumes power. The slope penalty also affects route choice and is tracked separately from predicted physical consumption.

**7. Is incremental search always faster?** In a [separate Python benchmark](PLANNERS5.md), LPA* used 29.5% fewer expansions than A* across 21 closures. Median wall time was 1.317 ms versus 0.393 ms. Repair involves extra bookkeeping. The experiment established equal route costs and measured time, while the precise source of the overhead still needs profiling.

**8. What does the six-wheel model add?** [The reduced solver](../+v5/roverStep.m) integrates wheel speeds and planar motion with steering, torque limits and traction. Terrain samples determine support quasi-statically. Wheel hop and post-tip dynamics are outside its scope. The [Simscape Multibody model](../+v5/buildMultibody.m) is a separate flat-plane bench. The 100 six-contact lunar assignments use the reduced solver.

**9. Why did five braking cases fail?** A stationary wheel on a slope needs enough tangential force to balance downhill gravity. The ideal friction limit requires μ ≥ tan θ. At 10°, tan θ is about 0.176. The [low-grip cases](PHYSICS5.md) set μ to 0.08, so holding was infeasible even with a zero request.

**10. What did the new controller improve?** Across 96 common synthetic successes, mean position RMSE dropped from 0.1214 m to 0.1152 m. Mean time increased by 6.76 s and mean battery use increased by 0.0141 Wh. Four other assignments aborted at the tilt limit. Several controller settings changed together, so the comparison cannot isolate one cause.

### Detection, communication and validation

**11. Did machine learning beat the rule?** In the [portable detector comparison](NAV5.md), the fixed deficit rule scored F1 0.987 and the guarded tree 0.916. The tree caught all 152 positive windows with 28 false alarms. The rule missed three and produced one false alarm. These were overlapping, synthetically labelled windows from 22 held-out drives. The alerts were scored offline.

**12. What does matching MATLAB in C++ establish?** The [MATLAB](evidence/v5/ros-matlab.csv) and [C++17](evidence/v5/ros-cpp.csv) detectors matched the same reference on 660 ticks including 132 sampled decisions. Maximum absolute output error was zero. On this host, median detector times ranged from 2.09 to 2.14 µs per tick in MATLAB and 14.21 to 16.41 ns in C++. These fixture timings exclude ROS and cannot predict microcontroller deadlines or classification accuracy.

**13. Which parts ran over ROS 2?** Two [local MATLAB nodes](../tests/testDds5.m) exchanged stamped motion observations and commands. The test also read 50 commands from a [rosbag](evidence/v5/command-bag/metadata.yaml), gave them new timestamps and verified all 50 twist payloads after DDS replay. A separate [Simscape terrain test](NETWORK5.md) ran 50 short drives in MATLAB with real local ROS 2 transport. The rover still travelled a median 7.71 cm after the command-loss latch. The [Python/C++ checks](evidence/v5/ros-offline.csv) bypass middleware. The full [Linux Jazzy graph](architecture5/ros2.png) still needs a multi-process launch.

**14. What failure would you show a reviewer?** The [cold DDS run](evidence/v5/dds-cold.csv) passed 28/30 trials. Two nominal trials triggered a 250 ms watchdog despite medians near 11 ms. Peak round trips reached 252 and 320 ms. After 40 zero-demand exchanges, the [repeat](evidence/v5/dds.csv) passed 30/30 with the same deadline and a peak of 67.62 ms. [Round-trip timing](ROS5.md) includes MATLAB dispatch, polling and control. One warmed run cannot guarantee startup reliability.

**15. Was slower driving responsible for the energy increase?** The [four-way study](FACTORIAL5.md) tested both settings on every map. The cap added 10.12 seconds and 22.45 mWh on average. The constant 8 W draw alone costs 8 × 10.12 / 3600 Wh, or 22.49 mWh. This supports a mechanism in the simulated power model. An actual rover could have a different balance of motor losses and constant draw.

**16. Why test a second simple rule?** The model received a better speed estimate. A [rule using that same estimate](SLIPSTUDY5.md) almost matched it on nominal data. The shifted test still favoured the classifier, but its probability calibration worsened. The project leaves it offline.

**17. What did a float conversion break?** A 10% battery value transmitted as a 32-bit float can become slightly larger than 0.1 when compared in double precision. The [guard](ROSREVIEW5.md) now uses the transmitted threshold. Show how a duplicate motion packet also fails to restart the stopped rover.

**18. What would you test next?** On an instrumented level rig, measure speed, wheel torque and travel after braking across the existing command grid. Reserve separate slopes for validation. The [model comparison](CONTACTSTUDY5.md) shows why contact settings can change the prediction by centimetres even on a level plane.
