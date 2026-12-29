# Detecting wheel spin from rover telemetry

**A simple threshold on corrected speed was competitive with the learned classifier.** In this offline experiment the logistic classifier reached 0.961 F1 under nominal conditions and 0.936 under a combined terrain and sensor shift. The existing fixed rule scored 0.766 and 0.831. When a simple threshold had access to the corrected estimate on fresh drives, the classifier's advantage shrank to 0.008 and 0.021. The nominal interval includes zero.

[Model and metrics](evidence/v5/slipstudy.json) · [Primary drive counts](evidence/v5/slipstudy.csv) · [Window probabilities](evidence/v5/slipstudy-predictions.csv) · [Follow-up drive counts](evidence/v5/slipstudy-rules.csv) · [Experiment code](../tools/slipstudy5.py)

## Primary comparison

Each row in a population covers the same 48 synthetic drives and 1,440 non-overlapping half-second windows. The model learned from 72 separate drives with 197 positive windows out of 2,160. Another 24 drives with 67 positives out of 720 supplied a decision threshold of 0.47. Both test populations remained unseen during training and threshold selection.

| Population | Detector | TP | FP | FN | TN | Precision | Recall | F1 |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| Nominal | Fixed deficit ≥0.20 | 113 | 52 | 17 | 1,258 | 0.685 | 0.869 | 0.766 |
| Nominal | Frozen tree | 86 | 7 | 44 | 1,303 | 0.925 | 0.662 | 0.771 |
| Nominal | Tree with onset and hold | 122 | 228 | 8 | 1,082 | 0.349 | 0.938 | 0.508 |
| Nominal | Logistic | 124 | 4 | 6 | 1,306 | 0.969 | 0.954 | 0.961 |
| Shifted | Fixed deficit ≥0.20 | 643 | 212 | 49 | 536 | 0.752 | 0.929 | 0.831 |
| Shifted | Frozen tree | 596 | 135 | 96 | 613 | 0.815 | 0.861 | 0.838 |
| Shifted | Tree with onset and hold | 637 | 291 | 55 | 457 | 0.686 | 0.921 | 0.786 |
| Shifted | Logistic | 661 | 59 | 31 | 689 | 0.918 | 0.955 | 0.936 |

The paired logistic minus fixed F1 difference with a 95% bootstrap interval was +0.195 [0.095, 0.311] nominal and +0.105 [0.059, 0.156] shifted. Each interval resamples whole drives. The guarded detector deliberately extends alerts by 0.8 s, which can count as a false positive after wheel speed recovers. The study scores detection, leaving the safety value of maintaining an alert untested.

Probability quality deteriorated under the shift. The Brier score (mean squared probability error, lower is better) rose from 0.0058 to 0.0474. Of 28 shifted windows with predictions from 0.6 to below 0.8, only 13 were positive despite a mean prediction of 0.717. Positive prevalence also rose from 9.0% to 48.1%. Differences between populations reflect both prevalence and difficulty.

## What does learning add beyond drift correction?

After observing the primary results we specified a second comparison, then generated 96 more drives. The thresholds for both simple rules came from the original validation split. The classifier, scaling and 0.47 threshold stayed frozen.

| Population | Detector | TP | FP | FN | TN | Precision | Recall | F1 |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| Nominal | Integrated deficit ≥0.30 | 92 | 15 | 58 | 1,275 | 0.860 | 0.613 | 0.716 |
| Nominal | Corrected positive deficit ≥0.22 | 139 | 3 | 11 | 1,287 | 0.979 | 0.927 | 0.952 |
| Nominal | Logistic | 143 | 5 | 7 | 1,285 | 0.966 | 0.953 | 0.960 |
| Shifted | Integrated deficit ≥0.30 | 492 | 136 | 127 | 685 | 0.783 | 0.795 | 0.789 |
| Shifted | Corrected positive deficit ≥0.22 | 573 | 92 | 46 | 729 | 0.862 | 0.926 | 0.893 |
| Shifted | Logistic | 571 | 60 | 48 | 761 | 0.905 | 0.922 | 0.914 |

The paired F1 advantage over the corrected rule was +0.008 [−0.021, 0.034] nominal and +0.021 [0.003, 0.042] shifted. In the shifted set the classifier removed 32 false positives at the cost of two extra misses. The corrected rule also clips negative deficits before averaging and uses its own tuned threshold. This comparison cannot isolate the contribution of drift correction alone. These intervals describe separate comparisons without a multiple-testing adjustment.

## How the experiment works

- **Drive.** Every 1.5 seconds the rover receives a speed from 0.22 to 0.83 m/s and a yaw demand from −0.38 to 0.38 rad/s. A sinusoidal surface adds local variation to a base grade. A strip across the path has reduced friction. The six wheel contacts evolve at 2.5 ms substeps. No detector steers the rover.
- **Target.** Each contact supplies the signed rim minus longitudinal ground velocity divided by the larger absolute speed with a 0.10 m/s floor. Take its positive part before averaging all 60 samples. The plant records slip at the start of the last integration substep and rim speed at the tick endpoint. The target is forward wheel spin, so reverse travel, braking slip and lateral sideslip need separate evaluations.
- **Measurements.** Independent random streams generate the world and observation errors for each seed. Each side reports its three wheels' mean rim speed. A forward accelerometer proxy uses the change in body speed corrected for yaw and lateral motion. The [companion localizer](../ros2_ws/src/selene_ros/selene_ros/core.py) integrates encoders and gyro, then accepts a noisy position at tick one and intermittently at 2 Hz. Only its projected longitudinal correction and fix tick reach the detectors.
- **Drift correction.** Integrate measured acceleration to obtain a speed estimate. Accumulate the estimated speed minus rim speed in metres since the last fix. At each subsequent fix subtract that drift from the longitudinal correction, divide by elapsed time, clip to ±0.15 m/s and add 35% to the speed estimate. The fix arrives at the current tick. This heuristic uses the localizer's blended innovation and can lag abrupt changes.
- **Classification.** Compute relative deficit as one minus estimated speed over mean rim speed, clipped to ±1 and set to zero for rim magnitudes up to 0.15 m/s. Combine raw and corrected deficits with acceleration, wheel motion, turning and fix statistics. The JSON lists the feature order, training means, scales, weights and intercept. A constant low-speed flag receives a unit scale and zero weight. Newton updates minimise summed logistic loss plus half the squared slope norm. The intercept is unpenalised.

| Design parameter | Nominal | Shifted |
|---|---:|---:|
| Base rise per metre | −0.06 to 0.09 m | 0.08 to 0.17 m |
| Friction coefficient in strip | 0.09–0.24 | 0.045–0.11 |
| Encoder noise per side | 0.003 m/s | 0.006 m/s |
| Gyro noise | 0.004 rad/s | 0.008 rad/s |
| Acceleration noise | 0.025 m/s² | 0.050 m/s² |
| Acceleration bias per drive | 0.006 m/s² | 0.012 m/s² |
| Position noise per axis | 0.020 m | 0.040 m |
| Probability of dropping a scheduled fix after tick one | 10% | 45% |

Noise and bias entries are standard deviations of zero-mean Gaussians. The artificial shift combines several effects and cannot isolate a single cause. Training and testing share one contact law, gravity compensation, a known starting rest condition and short drives. These assumptions limit transfer to hardware. The [portable navigation benchmark](NAV5.md) uses a different target and overlapping samples, so its scores are not directly comparable.

## Reproduce

From the repository root with Python 3.10+, NumPy and a C++17 compiler available as `c++`, run the following offline commands.

```sh
python3 tools/slipstudy5.py
python3 -m unittest discover -s tests -p 'testSlipStudy5.py' -v
```

The first command regenerates the four evidence files under `results/v5/slipstudy`. The second audits the archived records, including calibration, seed isolation, paired intervals, prefix invariance and a simulation replay from each test population. The full run used Python 3.13.5 and NumPy 2.5.3. Floating-point results can vary slightly by platform.

## Protocol fixed before the experiment

This offline follow-up tests whether training on contact dynamics helps detect sustained forward wheel spin. Keep the shipped portable detector and the original navigation benchmarks unchanged. The new classifier receives exactly the six fields sent to the C++ adapter. This study does not use any NASA site data.

- Simulate 15 s drives at 20 Hz in [the six-contact model](../tools/physics5.py). Randomise a grade, surface undulations, a low-friction patch, speed changes and turns for each drive. Start at rest. Include every drive and every complete, non-overlapping half-second window. Reset all detector state between drives.
- Mark a window positive if the mean positive part of simulated wheel slip over six contacts and ten ticks reaches 0.20 and the mean absolute true rim speed exceeds 0.15 m/s. Spin at one wheel contributes one sixth of the average. Braking slip is outside the target. These are engineering choices for this experiment.
- Use noisy encoder speeds, yaw rate, longitudinal acceleration with per-drive bias and intermittent position corrections. Compute features from current and past observations only. Exclude simulator state, motion demands, seed, terrain and contact forces from predictors.
- Use whole independent drives. Seeds 51000–51071 train a standardised L2 logistic regression with fixed regularisation. Seeds 52000–52023 select its F1 threshold on the grid 0.05 through 0.95 in steps of 0.01, breaking ties toward higher thresholds. Freeze before generating either test set. Seeds 53000–53047 test the training distribution. Seeds 54000–54047 test stronger grades, weaker traction, increased sensor errors and more missing fixes.
- Compare on identical histories with the portable fixed 20% rule, raw tree and guarded tree, sampling their outputs every tenth tick. All detectors still process every tick. Report pooled confusion counts, precision, recall and F1 separately for both test populations. Report Brier score and reliability bins for the logistic probabilities.
- Primary contrast is learned minus fixed F1. Report a 95% paired percentile interval from 5,000 bootstrap replicates resampling entire drives with replacement in each test population. Use seed 55000. Keep failures and negative differences in the report. These intervals describe test-drive variation conditional on the fitted model and simulator.

## Follow-up protocol fixed after the primary results

The trained model changes both the velocity estimate and the decision logic. To measure the benefit of learning beyond drift correction, freeze the fitted classifier and compare it with two simple alternatives. Tune a threshold on mean integrated-IMU deficit and another on mean positive fix-corrected deficit. Use only the original validation drives and the same grid and tie-break as above. Reuse the exact feature extractor. Use fresh seeds 56000–56047 for nominal and 57000–57047 for shifted conditions. Report all three confusion matrices and the paired logistic minus corrected-rule F1 intervals using the same procedure with bootstrap seed 58000. Keep the primary study separate.
