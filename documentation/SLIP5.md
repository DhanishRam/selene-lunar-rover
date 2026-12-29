# What the slip percentage means

The light-plant display estimates how often the latest completed detector window represented slip in a particular synthetic experiment. It conditions on the active detector and its held alert. Two drives with the same detector and alert therefore show the same percentage. The estimate describes a recent window, with no prediction about the next patch. It never changes a command or raises an alert.

Each quarter second, [runMission](../runMission.m) forms a target from the preceding half second, or the available quarter second for the first decision. The window is positive when mean simulated lost travel is at least 20% and mean absolute measured centre rim speed exceeds 0.15 m/s. Only the offline training and scoring code sees this label. [The display](../+v5/slipProbability.m) reads detector identity, the held alert and the timestamp. A nonempty body identifies the unsupported six-wheel model. No position, simulator slip, fault schedule or map identifier enters the estimate.

## Training and checks

[Training](../trainSlip5.m) uses fresh synthetic seeds 12001–12012. Each map has nominal and slip-patch conditions with the fixed rule and the frozen guarded tree. This makes 48 training assignments. The [lookup](../models/v5/slip-calibration.csv) stores positive and total window counts for each of four bins. A bin with k positives in n windows gives (k + 0.5) / (n + 1), a small correction to avoid exact zero or one. A bin needs at least 50 windows across at least four maps. Missing data, unsupported plant or detector, malformed counts and frames before 0.25 s give an unavailable value.

The lookup freezes before 24 additional assignments on seeds 12101–12106. No evaluation results, lunar maps or portable campaign observations enter the fit. The [counts](evidence/v5/slip-windows.csv) retain both splits and all outcomes. The [Brier score](evidence/v5/slip-check.csv) averages squared probability error over check windows. Lower is better. The comparators use the training prevalence for that detector or the unmodified binary alert.

| Detector | Held alert | Fit positives / windows | Display | Check positives / windows | Observed on check maps |
|---|---|---:|---:|---:|---:|
| Rule | No | 20 / 5,109 | 0.40% | 16 / 2,721 | 0.59% |
| Rule | Yes | 718 / 910 | 78.87% | 376 / 437 | 86.04% |
| Guarded tree | No | 2 / 5,168 | 0.05% | 4 / 2,734 | 0.15% |
| Guarded tree | Yes | 735 / 818 | 89.80% | 396 / 418 | 94.74% |

Both displays understated the observed alert-bin rates on the new maps. Mean squared errors for the fixed rule were 0.02237 for the display, 0.02438 for the binary alert and 0.10872 for training prevalence alone. The tree scores were 0.00820, 0.00825 and 0.11081 respectively. The difference between the tree display and its binary alert is small.

Overlapping windows, alert holds and repeated scenarios create dependence. Longer drives contribute more windows. Six check maps support descriptive comparisons only. A different slip prevalence, sensor model, alert hold, operator intervention or terrain may invalidate these frequencies. On lunar maps the display is only a synthetic reference. Neither lunar traction nor hardware reliability was measured.

## Reproduction

Run `setupSelene; testSlip5` to check the released lookup. Run `setupSelene; trainSlip5; testSlip5` to refit it in place and regenerate the two audit CSVs in `results/v5`. Both commands use base MATLAB and the shipped numerical tree. The [MATLAB test](../tests/testSlip5.m) also replays seed 12201 with and without the display and checks identical commands, alerts and truth. The [independent audit](../tests/testSlip5.py) recomputes the lookup and all three scores from the frozen counts using `python3 tests/testSlip5.py`.
