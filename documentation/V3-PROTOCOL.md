# SELENE 3.0 evaluation protocol

The version 2 benchmark stays frozen. The speed diagnostic at seeds 3001–3012 is a regression test. It was used to identify the failure, so it cannot support a new generalisation claim.

## Detection

Train only on seeds 4001–4024. The collection policy B estimates pose with the filter and never slows in response to a slip alert. Within each map, draw three cruise speeds independently of traction. At each speed collect clean, obstacle, spatial slip and time-limited slip drives. The first three conditions control for mobility and environment. The additional pulse covers both moderate and severe slip. Wheel asymmetry varies independently. The model receives no command, absolute speed, timing, scenario ID, previous alert, action or true state.

Sensor features are computed from the most recent half-second, sampled every 0.25 s. Integrate measured longitudinal acceleration from rest, resetting to zero only on near-stationary wheel readings. Compare the result with encoder travel as a dimensionless speed deficit. The remaining inputs are mean absolute yaw disagreement, mean absolute acceleration, the latest accepted longitudinal landmark correction rate and a missing-correction bit. Labels retain the previous definition of at least 20% simulated lost travel with observed motion above 0.15 m/s. A held alarm lasts 0.8 s after a positive sample. An episode ends at the last contiguous labelled window. The matching interval extends by 0.5 s unless another episode starts first. An existing alarm can count at onset. Also measure window overlap and false starts per recorded minute.

Select a classification tree with a cap of 3, 7 or 15 splits and at least 30 observations per leaf. Each candidate drives its own 200 validation missions on seeds 4101–4108 across five conditions and five speeds. Rank by collisions, unsafe restarts, missed episodes, false alarm rate, mean delay and simplicity, in that order. The exporter must agree with native predictions on every training window.

## Fresh evaluation

After choosing the tree, compare rule, legacy tree and v3 tree on new maps 5001–5012. Use 0.52, 0.64, 0.70, 0.71, 0.72, 0.86, 0.95 and 1.02 m/s. Pair all methods on the same seed, speed, terrain, sensor noise and condition. Use nominal, slip, landmark loss, obstruction and combined conditions. Each method drives 480 missions. Vary left versus right traction by map. Allow 145 s and 0.65 Wh equally to accommodate the slowest drives. Do not combine these totals with the original 3,400. Retain every assigned outcome.

The diagnostic must show no missed episodes at the four original speeds. For an improved detector claim on fresh maps require no more missed episodes than fixed rules at any speed, fewer false starts per minute overall, and no collisions, unsafe restarts or model fallbacks. Report completion independently. Keep fixed rules as default unless the original promotion rule is met as well.

The varied terrain demonstration, multiple scans, sensor delay tests and D* Lite experiment are additional engineering checks outside those counts. These simulations do not establish hardware safety or general planetary performance.

## Second evaluation after the braking regression

The initial comparison on 5001–5012 failed its per-speed criterion. The two missed episodes on seeds 5009 and 5010 at 0.64 m/s lasted one labelled window just before rest. Braking diluted the average deficit. Those cases now serve only as regression fixtures. Keep the selected model and first results unchanged.

Add one sensor check in parallel with the tree. At an encoder speed above 0.15 m/s, compare each change in measured rim speed with the simultaneous acceleration integral. A discrepancy greater than 20% of prior forward speed signals a possible abrupt slip. Evaluate the older quarter of a second of the current half-second window to align the onset with sustained motion loss. Apply the same alert hold as before. This uses no commanded speed or class label. The guard addresses abrupt entry into a patch. Gradual slip and accelerometer bias remain risks.

Freeze this combined detector before a separate confirmation on seeds 5201–5212. Use the same eight speeds, five conditions, budgets, scoring and per-speed criterion as the first evaluation. Run the fixed rule, v2 tree, frozen v3 tree alone and v3 tree with the guard on each case. Total 1,920 drives. Compare the guarded detector to the fixed rule. Report the unguarded tree to isolate the effect of the extra check. Retain the rule as default unless paired completion improves without a safety regression. These 12 maps are independent of the first evaluation but come from the same synthetic generator.
