# SELENE slip detector in C++17

[SlipDetector](slip_detector.hpp) reproduces the guarded v3 detector used in SELENE 4. It processes one sensor reading every 50 ms using an 11-entry ring and fixed-size state. The update performs no heap allocation or file I/O. It needs only the two header files and the C++17 standard library. Timing on a flight computer has not been measured.

## Build and run

From the repository root, run these commands on macOS or Linux. No MATLAB installation is needed for the included fixtures.

```sh
cmake -S portable -B /tmp/selene-detector
cmake --build /tmp/selene-detector
ctest --test-dir /tmp/selene-detector --output-on-failure
/tmp/selene-detector/replay < portable/fixtures/pulse.csv
```

To use a compiler directly, the following commands build the example and check a paired trace.

```sh
c++ -std=c++17 -O2 -ffp-contract=off portable/replay.cpp -o /tmp/selene-replay
/tmp/selene-replay --check portable/fixtures/pulse.csv portable/fixtures/pulse.expected.csv
```

## Streaming interface

Create a detector for each mission. Feed measurements in order from tick 1. Call `reset()` at the start of a new mission. The CSV utility reads the same six fields shown here.

```cpp
#include "slip_detector.hpp"

selene::SlipDetector detector;
auto decision = detector.update({0.42, 0.43, 0.018, 0.12, 0, 0.0});
```

| Field | Onboard source |
|---|---|
| `left_mps`, `right_mps` | Measured wheel rim speeds in m/s |
| `gyro_radps` | Measured yaw rate in rad/s |
| `accel_mps2` | Measured longitudinal acceleration in m/s² |
| `fix_tick` | Acquisition tick of the landmark fix accepted on this tick, or zero |
| `correction_m` | Longitudinal correction in metres returned by the EKF on acceptance, or zero |

The EKF supplies the position before correction minus the corrected position, projected onto the corrected heading at acquisition. The detector divides this by elapsed acquisition time since the preceding accepted fix, initially measured from launch. A correction older than 1.25 s is marked missing. The EKF itself remains upstream. No commanded velocity, fault schedule, simulator pose or slip label enters this interface.

An empty optional signals invalid input. Nonfinite values, an unstamped nonzero correction, future, repeated, out-of-order or more than two-second-old fixes leave detector state unchanged. Correct the reading before advancing to the next tick.

On a valid tick, `decision->alert` is the current held output. Every fifth tick, `sampled` is true and `tree`, `onset` and `features` contain the new decision. The first decision uses five readings. Subsequent decisions average ten readings for the first three features. They are the relative encoder deficit from integrated acceleration, absolute encoder/gyro yaw disagreement and absolute acceleration. The other features are the latest correction rate and a missing-fix bit. The onset guard compares the change in wheel speed with measured acceleration over the older five intervals of the window. Either trigger refreshes the 0.8 s hold. The detector checks expiration only at decision ticks, so a single trigger stays visible for 20 ticks.

## Verify against MATLAB

The included files contain the first 220 ticks of each drive. Sensor inputs and expected outputs are separate. `--check` requires exact agreement on sampling, tree, onset, missing-fix and alert flags and allows at most 1e-12 absolute error on continuous features. The unit test also covers threshold equality, overlapping holds, invalid input, reset, missing fixes and startup sampling.

These are the full development traces checked with MATLAB R2026b and Apple Clang 21. All 838 decisions and 4,191 tick-level alert values matched. The maximum absolute feature difference was zero on this build.

| Recording | Seed | Conditions | Ticks | Decisions | Alert ticks |
|---|---:|---|---:|---:|---:|
| combined | 6401 | Varied terrain, slip, landmark loss and obstacles | 1,805 | 361 | 300 |
| delayed | 6402 | Varied terrain, obstacles, 250 ms delay and loss from 5 to 9 s | 1,611 | 322 | 0 |
| pulse | 6403 | Classic terrain, a 100 ms slip pulse at 2.15 s | 775 | 155 | 20 |

The pulse triggers the onset guard alone. This comparison checks implementation agreement. It does not measure detector accuracy on new terrain.

To regenerate the full traces in MATLAB, run

```matlab
exportDetector4('/tmp/selene-full-replay',true)
```

Then check them from the repository root.

```sh
cmp portable/generated_tree.hpp /tmp/selene-full-replay/generated_tree.hpp
cmake -S portable -B /tmp/selene-full-build -DFIXTURES=/tmp/selene-full-replay/fixtures
cmake --build /tmp/selene-full-build
ctest --test-dir /tmp/selene-full-build --verbose
```

Running `exportDetector4()` without arguments rewrites the bundled short fixtures and [generated model](generated_tree.hpp) from `models/selene-v3.mat`. The exporter replays received observations through the timestamped EKF to recover the accepted correction and checks its state and acceptance against each MATLAB log.

## Separate six-contact research model

[WheelSpin](wheel_spin.hpp) reads the same six sensor fields but requires same-tick fixes. It produces one probability every ten samples. See the [streaming comparison](../documentation/SPIN5.md) for raw replay, state size, error bounds and the distinction from the original detector. The CMake build checks both implementations.
