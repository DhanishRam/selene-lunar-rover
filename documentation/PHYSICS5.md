# Six-wheel dynamics and braking on lunar slopes

A zero velocity request does not ensure the vehicle has stopped. At a 0.60 m/s demand the reduced plant travelled **0.182 m** after the brake command on level ground and **0.332 m** on a 10° descent. When friction dropped to 0.08 on that descent, the vehicle was still moving at **1.06 m/s** three seconds after the stop command. The safety monitor needs an independent motion check.

## What ran on this machine

| Experiment | Execution and scope |
|---|---|
| [Python reduced plant](../tools/physics5.py) | The solver tracks six wheel rates, steering and planar motion with quasi-static terrain support. The archive contains [60 controlled trials](evidence/v5/physics-runs.csv), [run metadata](evidence/v5/physics-summary.json) and a [16 s replay](evidence/v5/physics-drive.csv). |
| [Smooth-wheel soil model](../tools/physics5_soil.py) | [Nine sensitivity cases](evidence/v5/physics-soil.csv) used literature parameters. Local soil properties remain unknown. |
| [Native MATLAB dynamics](../+v5/roverStep.m) | The [plant test passed](evidence/v5/check-plant.csv) against the Python replay. In the separate [MATLAB mission study](NATIVE5.md), the six-contact and light profiles each completed 42 of 100 assigned lunar windows. Each profile rejected 58 before launch. |
| [Simulink closed loop](../models/v5/selene5PhysicalLoop.slx) | The [20 Hz feedback test passed](evidence/v5/check-simulink.csv) on Connecting ridge, window 13. It compared 161 positions with the [Python reference](evidence/v5/physics-site01-tile13.csv). The speed and turn requests came from a schedule. |
| [Simscape Multibody bench](../models/v5/selene5LunarBench.slx) | The [two-second build test passed](evidence/v5/check-multibody.csv). The first timing protocol failed all 50 cases. After extending the settling and braking intervals, all [50 flat-plane cases](evidence/v5/simscape.csv) passed. Five solver refinements also passed. The [bench analysis](BENCH5.md) preserves the failed sweep and checks the force and motion records. |
| [Terrain feedback experiment](NETWORK5.md) | Wheel point clouds interact with a gridded surface. A separate pair of ROS 2 nodes carries the observation and the commanded twist. |

These experiments answer different questions. The Python matrix tests controlled slope and traction changes. MATLAB and Simulink check the reduced equations and feedback implementation. The Multibody bench resolves a free chassis and disk contact over short motion on a level plane. The 50 bench settings do not count as 50 autonomous lunar traverses. All results here come from simulation.

## Reproduce

From the repository root, use Python 3.10 or newer. The first two commands use the standard library. The final command requires NumPy to read the terrain windows and consumes the first command's CSV. The default output directory is `results/v5`. Only pass an explicit `--out` directory if a separate run is desired.

```sh
python3 tools/physics5_validate.py
python3 tools/physics5_soil.py
python3 tools/physics5_compare.py
```

The validator checks URDF masses, inertia, neutral wheel positions, drive limits and the six-contact model. It also checks zero charge, malformed demands, grid edges, missing heights, six static cross slopes from 0° to 50° and a grade with insufficient friction. The 12 dynamic cases each run at requested speeds of 0.4, 0.5, 0.6, 0.7 and 0.8 m/s. Each includes three seconds of braking. These are deterministic engineering cases, so a confidence interval on the fraction that parked would be misleading. A repeat reproduced the numeric CSV fields exactly except execution time and real-time factor.

To replay a command history, supply a numeric CSV heightfield in metres, southernmost row first, with one-metre spacing. Use a CSV with header `t,v,w` in seconds, m/s and rad/s. Time starts at zero and subsequent intervals must be positive and at most one second. Each row applies until the next timestamp. The last timestamp terminates the recording. A wheel leaving the raster or entering a missing support neighbourhood raises an error.

```sh
python3 tools/physics5.py --dem heights.csv --commands drive.csv --start 2 12 0 --out results/v5/trace.csv
```

The MATLAB entry points are separate, allowing the reduced solver to run without Python or Simscape.

```matlab
setupSelene()
map = v5.lunarTerrain(struct('site','Site01','tile',13));
Z = map.z;
Z(map.missing) = NaN;
s = v5.roverInitial([2 12 0]);
for k = 1:160
    [s, telemetry] = v5.roverStep(s,Z,[.4*(k<=120) 0]);
end
testPhysics5()                                % Compare MATLAB and recorded Python
[response, file] = v5.physicalLoop();          % Simulink, normal simulation mode
plot(response.truth.Time,response.truth.Data(:,1))
close_system('selene5PhysicalLoop',0)
[model, folder] = v5.buildMultibody(true);     % Also requires Simscape Multibody
close_system(model,0)
verifyV5(["plant" "simulink" "multibody"])     % Regenerate the test status files
```

### What the agreement checks establish

The [MATLAB test](../tests/testPhysics5.m) reads the initial sample and advances 320 times by 0.05 s. At each update it requires the norm of the x, y and yaw differences to stay below 10⁻⁵ in the stored metre and radian units. The separate tolerances are 10⁻⁶ Wh for remaining energy, 10⁻⁵ rad for pitch and 10⁻⁴ N per wheel for normal force. The same test runs the original v4 light model for five speed settings and checks distance, braking travel and energy against the analytical specialisation. These tolerances describe test bounds. They are not measured maximum errors.

The first [Simulink build](../+v5/physicalLoop.m) requested extrapolation after the last input sample with interpolation disabled. The revised demand block holds the final value. On the successful rerun, every x and y difference from the [reference recording](evidence/v5/physics-site01-tile13.csv) was below 0.1 mm, the controller received two sensor channels and the plant finished parked. This tests consistency with the [independently executed Python loop](../tools/physics5_compare.py). Both implementations share modelling assumptions, so their agreement cannot establish physical accuracy.

The checked models above are ready to open. Keep the repository root on the MATLAB path and run `addpath(fullfile(pwd,'models','v5'))` from that root for the Level-2 block. Close the corresponding diagram before regenerating a model. Each generator uses a separate subfolder of `results/v5`. To exercise just the feedback loop, use `testPhysics5(false,false,true)`. The optional [live Python bridge](../+v5/physicalReplay.m) has a separate check, `testPhysics5(true,false,false)`. The recorded checks here used archived Python samples and did not invoke this bridge.

## Geometry and assumptions

The architecture follows [NASA's six-motor, four-steering-wheel rocker-bogie description](https://science.nasa.gov/mission/mars-2020-perseverance/rover-components/). The dimensions and masses are for an original educational rover. The [URDF](../ros2_ws/src/selene_ros/urdf/selene.urdf) defines the common neutral pose. The Python audit sums the masses and applies the parallel-axis theorem to the link inertias.

| Quantity | Value and rationale |
|---|---|
| Gravity | 1.62 m/s² from the [NASA Moon Fact Sheet](https://nssdc.gsfc.nasa.gov/planetary/factsheet/moonfact.html). |
| Wheel and track | Radius 0.14 m, track 0.58 m and target ceiling 8 rad/s inherited from [v4](../rover/roverConfig.m). Wheel width 0.09 m and longitudinal centres +0.40, 0, −0.40 m leave clearance between adjacent wheels. |
| Chassis and suspension | Chassis 0.60 × 0.42 × 0.20 m and 18 kg. Two 1 kg rockers, two 0.6 kg bogies, six 0.2 kg hubs and six 0.8 kg wheels form a 27.2 kg mass budget. These values approximate a centrally loaded vehicle and permit load transfer experiments. |
| Neutral mass properties | CG at x = −0.00147 m, y ≈ 0 m and height 0.28314 m. Yaw inertia 2.24872 kg·m². Solid-cylinder wheel spin inertia 0.00784 kg·m². The reduced plant holds these aggregate properties constant through articulation. |
| Motors and steering | ±0.95 N·m per wheel covers nominal static traction torque of about 0.66 N·m at μ = 0.64. Velocity gain 0.65 N·m per rad/s gives a nominal unloaded time constant of 12 ms. Front and rear hubs steer up to ±0.75 rad at 1.8 rad/s. The limits and gains are test assumptions. |
| Electrical load | The 8 W electronics demand and 0.75 Wh test allocation match the v4 varied case. A fixed 78% motoring efficiency represents losses. No regeneration, voltage, temperature, steering power, stall current or pack model. |
| Surface | Nominal μ = 0.64 and rolling coefficient 0.035 are synthetic. Lower values test traction limits. Gravity, wheel loads and a spatial μ function can change the dynamics. A DEM provides height only. |
| Safety | A 35 mm centre-of-pressure margin reserves about 12% of half-track. ±0.55 rad articulation matches the URDF limit. Both are simulation limits requiring calibration. |

The chassis origin is 0.34 m above level ground. Body axes point forward, left and up. CSV pitch is positive nose-up and roll is positive left-up. Relative rocker and bogie angles use front-up as positive. Negate pitch and rocker/bogie angles for a right-handed rotation about positive Y. Wheel rates use positive Y for forward motion. The suffix order is lf, lm, lr, rf, rm, rr. Height is the contact elevation. Wheel angular position, steering and joint angles are in radians. Margin and positions are in metres. Normal and traction forces are in newtons. Torque is in N·m. Power is the previous interval's average electrical load.

## Reduced equations

Six terrain samples under the nominal wheel positions establish the support shape. Each rocker slope uses the front contact and the mean of the other two contacts, 0.60 m apart. The bogie uses the middle and rear contact 0.40 m apart. The chassis pitch averages the two rocker angles. Roll comes from the side-to-side mean height difference. This linearised kinematic closure keeps the horizontal contact offsets fixed. Vertical motion, roll and pitch are algebraic. It cannot resolve wheel hop, a vertical impact, a free fall or the dynamics after tipping.

For a support normal acceleration magnitude `gn`, longitudinal and lateral gravity components `gx,gy`, CG height `h` and 80 ms filtered acceleration `ax,ay`, the estimated centre of pressure is

```text
px = xCG + h (gx − ax) / gn
py =       h (gy − ay) / gn
margin = min(0.40 − |px|, 0.29 − |py|)
```

The load split conserves the support resultant and centre of pressure inside the support rectangle. The middle axle takes one third of the load until an end axle would unload. Remaining load then moves to the edge. Crossing the limit latches a zero demand. The static side-tip estimate is 45.69° for this geometry, before applying any reserve. A rollover detector cannot establish that the rover will stay upright.

The controller projects a desired body twist into each steering frame. A proportional servo requests torque from each wheel speed error. Rolling and lateral slip share a friction circle, using a smooth saturation to prevent a discontinuity at zero relative speed. Forward, lateral and yaw accelerations come from summed forces and moments. The default integrator updates velocities every 2.5 ms and uses mean velocities for position.

```text
Iwheel dω/dt = τ − R Fdrive
|Ftangent| = μ N tanh(|vrelative| / 0.075)
Frolling = 0.035 N tanh(vlongitudinal / 0.025)
P = 8 W + Σ max(0, τ ωmean) / 0.78
```

The two smoothing speeds are in m/s. The position of the friction circle opposes contact slip. The additional rolling term opposes translational motion. Slip is normalised by the largest of rim speed magnitude, surface speed magnitude and 0.10 m/s. Achieved speed can exceed a requested speed on a descent. The 8 rad/s ceiling limits the reference, not passive rotation from external forces.

A first velocity-only brake implementation crept at about 0.048 m/s on a 10° descent. The revised parking brake captures below 0.06 m/s, 0.10 rad/s yaw and 0.45 rad/s per shaft only if static friction, holding torque and support permit it. It dissipates the remaining kinetic energy. A negative friction test rejects any solution that simply sets velocity to zero regardless of slope.

## Comparisons and failure cases

| Case at 0.60 m/s demand | Prediction or check | Observed in the reduced model |
|---|---|---|
| Launch | Friction ceiling μg = 1.037 m/s² | Mean over 0.20 s was 0.942 m/s². Motor transients and rolling resistance consume margin. |
| Cruise | 0.60 m/s command | 0.588 m/s. A proportional actuator requires residual speed error under load. |
| Turning | 0.20 rad/s yaw gives nominal radius 3.00 m | 2.994 m from settled speed divided by measured yaw rate. |
| Climb | Grade work raises energy use | 0.03271 Wh at +10° versus 0.02452 Wh level, six seconds driving and three braking. |
| Braking | Lower bound from friction, before low-speed capture | 0.182 m flat and 0.332 m at −10°. The downhill approach speed also increased. |
| Slip | Low friction should reduce launch acceleration | Mean absolute slip during the first 0.5 s rose from 0.454 to 0.948 when μ fell to 0.09. |
| Asymmetric obstacles | Opposite sides encounter bumps at different times | Peak roll 5.43° and bogie deflection 12.05°. |
| Crest | Cross a smooth 0.11 m synthetic rise | Peak pitch 8.92° and final x = 4.66 m. This is a rounded obstacle. A step edge could behave differently. |
| Insufficient traction | tan(10°) = 0.176 exceeds μ = 0.08 | All five requests failed to park. Final speeds ranged from 0.916 to 1.198 m/s. |

The five level [lightweight comparisons](evidence/v5/physics-comparison.csv) use the straight, slip-free specialization of [the original v4 drive](../rover/roverStep.m) in Python, with 6 N resistance, 50 ms samples and matching demand histories. At 0.60 m/s the lightweight equation model travelled 3.538 m and the reduced plant 3.497 m. Their braking distances were 0.066 and 0.182 m. The models use different motor and resistance laws. The discrepancy motivates a separate braking test. Neither model has a measured rover reference.

The largest absolute mechanical work residual across five flat cruise runs was 0.00179 J. Across the complete matrix the worst residual was 0.406 J. The energy balance includes shaft work, braking, rolling and slip dissipation, potential energy change and final kinetic energy. It omits rotational energy in pitch and roll and uses approximate support geometry. Electrical discharge was checked against the integrated demand separately. On the crest runs, changing the step from 2.5 to 1.25 ms changed the position at brake onset by at most 0.063 mm. Error did not decrease monotonically for all 5, 2.5 and 1.25 ms comparisons, so no convergence order is asserted.

The 60 drives cover 540 simulated seconds. The first timed loops took 2.77 s on the local computer. A repeat took 4.22 s. The first process reached 21.4 MB peak resident memory including the Python runtime. Timings exclude report generation and do not imply onboard timing guarantees.

## Optional soil model

The [NASA terramechanics white paper by Li and Bingham](https://ntrs.nasa.gov/citations/20220010732) motivates a separate Python sensitivity model. It uses the n = 1 pressure–sinkage relation, compression drag and smooth-wheel thrust in equations 7–10 and 23–25. The implementation uses Table 1's friction modulus of 820,000 N/m³. The prose lists 830,000 N/m³. Other illustrative inputs are cohesion modulus 1,400 N/m², cohesion 170 Pa and shear length 0.018 m. Internal friction angle varies from 30° to 40°.

```python
from physics5 import Rover
from physics5_soil import Soil
p = Rover(soil=Soil(phi_deg=35))
sample = p.step(.6, 0.)
```

Run the snippet from `tools`. The shear law limits the longitudinal contact force and scales the common 2-D traction vector to preserve dissipation. It applies absolute regularised slip to braking as a modelling assumption. The slope still acts through the body equations. Compression drag augments rolling resistance. At +10°, the speed after a six-second 0.60 m/s command varied from 0.135 to 0.289 m/s across the three friction angles. These are parameter sensitivities. No parameter was inferred from elevation. Predicted sinkage affects available thrust and drag, with no evolving track geometry, bulldozing, grousers, repeated-pass compaction or geotechnical validation.

## Integration boundaries

- The [Site01 development exercise](evidence/v5/physics-site01-tile13.csv) used the local 1 m grid interpolated from 5 m elevations. A 0.40 m/s request lasted six seconds. A 0.08 rad/s turn lasted two seconds. It parked after 2.395 m of travel and used 0.01911 Wh over eight seconds. Wheel-scale relief was unresolved. The instrument fixture combines quantised middle-wheel readings and a biased gyro with deterministic periodic errors. No held-out tile informed this exercise.
- The native [Level-2 block](../models/v5/seleneWheelPlant5.m) exposes sensor estimates on one port and isolated scoring truth on another. The feedback path adds one quarter of measured speed and yaw errors to the requests, with zero-command override and saturation. The 29 recorded plant states follow the order in [roverInitial](../+v5/roverInitial.m). This model is intended for normal mode, without code generation.
- The [Multibody generator](../+v5/buildMultibody.m) imports the URDF under a floating base, creates six contact disks, six motor loops and four steering servos, and couples the two rockers with a spring and damper. The base model applies a 2.5 rad/s shaft request at 0.25 s. The [instrumented sweep](../benchStudy5.m) changes this schedule in memory and adds force, motion and braking measurements. See [the bench results](BENCH5.md) for timing, checks and solver sensitivity.
- MathWorks documents the [URDF mapping and floating joint](https://www.mathworks.com/help/sm/ug/urdf-import.html), [disk orientation](https://www.mathworks.com/help/sm/ref/disk.html), [contact pair restrictions](https://www.mathworks.com/help/sm/ref/spatialcontactforce.html) and [connection API](https://www.mathworks.com/help/simscape/ref/simscape.addconnection.html). A disk can interact with an infinite plane. A terrain grid instead needs points or point clouds. The builder rejects unexpected mask fields or absent ports so a failed setup cannot quietly use incorrect gravity.
