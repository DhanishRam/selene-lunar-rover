# Streaming wheel-spin inference

The [six-contact experiment](SLIPSTUDY5.md) freezes a logistic classifier trained on simulated measurements. The [C++17 implementation](../portable/wheel_spin.hpp) takes one reading at a time, holds fixed-size state, and never reads the simulated contact labels. It uses the same ordered coefficients as the [Python reference](../tools/slipstudy5.py). An independent [MATLAB implementation](../+v5/spinPredict.m) accepts a complete drive and produces the same sequence of half-second outputs by design. The deployed simulation still uses its existing detector.

## What was measured

A local Apple silicon C++ build replayed the **28,800 raw sensor ticks** behind the 96 primary evaluation drives. All **2,880** decisions matched the archived Python predictions at a threshold of 0.47. There were 848 alerts. The largest absolute probability difference was 7.78 × 10⁻¹⁶ or less. The C++ object occupied 200 bytes in this build. This excludes stack space, constants, executable code and runtime overhead. No microcontroller timing or memory budget was measured.

[C++ result](evidence/v5/spin-parity.json) · [Python predictions](evidence/v5/slipstudy-predictions.csv) · [Model parameters](evidence/v5/slipstudy.json) · [Reproduction code](../tools/spin5.py)

## Reproduce

From the project root, run the fast fixture test or regenerate all primary evaluation measurements. Full mode uses Python 3.10+, NumPy and a C++17 compiler.

```sh
python3 tools/spin5.py
python3 tools/spin5.py --full
```

The short test reads two separate drives, seeds 61001 and 62001. Full mode rebuilds the 96 primary test drives, checks each Python probability against the saved table, and replays the resulting measurements in C++. It also writes `results/v5/spin-inputs.csv` for a MATLAB check. To regenerate the two tracked fixtures and model header intentionally, run `python3 tools/spin5.py --export` in a separate working copy.

```matlab
verifySpin5()
verifySpin5('results/v5/spin-inputs.csv')
```

Only the first MATLAB command uses the included fixture. The second requires a prior full Python run. Check [release verification](VERIFICATION5.md) for the actual scope exercised on this build.

## Interface and limitations

- Begin each drive at rest. Provide one row every 50 ms with left and right encoder rim speeds in m/s, gyro yaw rate in rad/s, forward acceleration in m/s², the one-based tick of a position fix and the forward position correction in metres. Put zeros in both fix fields when there is no correction.
- The input has six fields. The other fixture columns are seed, sample number and two expected outputs. The classifier never receives those four columns. A value of −1 in either expected output indicates an incomplete window.
- The C++ method returns an empty optional on a malformed reading. State remains unchanged. Check the sampled flag before using the alert. The MATLAB function rejects a drive containing an invalid fix timestamp. Both versions require same-tick fixes. The main mission estimator also handles delays, so substituting this adapter directly would violate the input contract.
- Each window contains ten new ticks. Truncating a sequence discards the incomplete tail. Sensor drift and bias can spoil probability calibration. The [paired comparison](SLIPSTUDY5.md) shows how much the choice of corrected baseline matters.
