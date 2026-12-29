# Rover dynamics and model agreement

The MATLAB drive and the two Simulink diagrams agreed within the planned tolerances on nine 60 s replays. The largest position and heading differences occurred during asymmetric slip. These checks verify agreement between two implementations of a synthetic planar model. They provide no measurement of real lunar traction or battery life.

## Reproduce the comparison

From the repository root in MATLAB with Simulink installed, run

```matlab
addpath('rover','tests')
for id = [21:28 31:34]
    checkDrive(id)
end
errors = checkDrive(30, true)   % omit true to skip the three overlay figures
```

T30 loads the saved models, uses the project waypoint tracker in `navigation/followRoute.m` and returns a table of maximum discrepancies. T22 and T23 also check analytic straight motion and a constant-radius arc independently of Simulink. The arc test checks every tick against continuous circular motion within 0.1 mm for the specified trajectory. T29 covers collision geometry separately.

Use `open_system('motionController')` or `open_system('roverDynamics')` to inspect a diagram. Both use standard blocks, fixed-step discrete time and parameters stored in the model workspace. To regenerate the diagrams after changing `roverConfig.m`, close both models and run `buildDriveModels`. Regeneration replaces the two SLX files.

## Interface and timing

| Model | Scalar inputs in port order | Scalar outputs in port order |
| --- | --- | --- |
| `motionController.slx` | Speed (m/s), yaw rate (rad/s) | Target left and right wheel rates (rad/s) |
| `roverDynamics.slx` | Left and right targets (rad/s), left and right slip fractions, resistance (N) | East (m), north (m), heading (rad), left and right wheel rates (rad/s), charge (Wh), load (W) |

At time `t(k)`, each state output is the value before the next update. The current command drives the interval starting at `t(k)`. The load output is the power demand during that interval. A replay starts at the origin, pointing east, at rest with a full battery. It compares 1,201 state samples and 1,200 power intervals at 0.05 s spacing. T30 checks timestamp alignment before comparing output values.

Each replay supplies the same speed and yaw requests to both controllers. The Simulink controller outputs drive the Simulink plant. MATLAB uses `wheelController` and `roverStep`. The two implementations share parameters and inputs. Simulink uses an effective wheel radius to scale commands, subtracts lost travel from rim speed and wraps angles with sine, cosine and atan2. MATLAB scales angular speeds, multiplies by traction and wraps with modulo arithmetic.

The waypoint run integrates ideal encoder readings from the known launch pose. It records requests from the MATLAB tracker while following (8, 0), (8, 6), (1, 6) and (1, 2), advancing within 0.23 m of the estimated position. Simulink replays those requests. The obstacle and slip recovery runs use scripted commands to test drive responses. The mission tests cover detection and routing decisions.

## Assumptions

All coefficients are synthetic and defined in `rover/roverConfig.m`. Wheel radius is 0.14 m and track width is 0.58 m. For requested forward speed v and yaw rate Ω, the controller computes left and right wheel rates `(v ∓ 0.29 Ω) / 0.14`. It scales both rates uniformly to keep magnitudes at or below 8 rad/s. Motor acceleration is limited to 9 rad/s² and braking to 16 rad/s². A motor stops before reversing.

After updating the motors, each wheel has rim speed `r ω`, lost speed `r ω s` and ground speed `r ω (1 − s)`. True slip fractions s range from zero to one. The mean ground speed gives v and the right minus left speed divided by track gives Ω. The axle centre advances along the heading at the midpoint of the interval. Heading is wrapped modulo a full revolution. This approximation excludes lateral skid, suspension, soil deformation and wheel torque transients.

For nonnegative resistance F, the electrical load in W is

```text
P = 8 + F |v| + 1.1 |Ω| + 4 (|r ωL sL| + |r ωR sR|)
```

The constant term represents electronics, the turn coefficient is in W per rad/s and the slip coefficient is in W per m/s. The model deducts `P dt / 3600` Wh and clips charge to [0, 0.48] Wh. Resistance affects energy use only. When charge reaches zero, the next interval commands braking even if a drive request remains. The load signal continues to describe demand at zero charge. The model omits voltage, temperature and regeneration.

## Measured maximum absolute differences

MATLAB and Simulink R2026b, 64-bit double precision. Position uses planar Euclidean distance. Heading uses the shortest angular difference. Charge is expressed in percentage points of capacity.

| Run | Position (m) | Heading (°) | Charge (pp) |
| --- | ---: | ---: | ---: |
| Straight | 0 | 0 | 0 |
| Arc | 9.5582e-14 | 2.0737e-12 | 0 |
| Spin | 0 | 5.4706e-12 | 0 |
| Braking and reverse | 0 | 0 | 0 |
| Asymmetric slip | 5.6249e-13 | 9.5289e-12 | 0 |
| Slip slowdown | 1.4134e-14 | 1.0941e-12 | 0 |
| Obstacle stop | 1.0403e-13 | 8.6511e-13 | 0 |
| Waypoints | 2.9790e-14 | 2.7989e-13 | 0 |
| Battery depletion | 5.2378e-13 | 4.8599e-12 | 0 |
| **Acceptance limit** | **0.01** | **0.1** | **0.1** |

Wheel requests and achieved rates matched exactly for these inputs. Maximum power discrepancy was 1.7764e-15 W. T30 also enforces limits of 1e-10 rad/s for each command and shaft rate and 1e-9 W for load.
