# How much do contact assumptions change braking distance?

At **3 rad/s straight ahead**, the nominal planar model predicted 98.0 mm of travel after braking. [Simscape Multibody](BENCH5.md) recorded 152.6 mm. Using the disk contact settings and actuator lag brought the prediction to 152.6 mm after rounding. That agreement depends on the contact model. The **54.6 mm underestimate** in the first calculation would matter when placing a stop line.

Across the [50 level-plane commands](evidence/v5/simscape.csv), the mean absolute braking error fell from **27.17 mm to 0.79 mm**. The final model still underestimated braking travel in 26 cases, by up to 1.05 mm. None of these distances establishes a safe stopping margin on terrain.

![Forward displacement flattens above 3 rad/s on the bench and in the disk profile. The largest braking overprediction occurs at 2.5 rad/s and 0.25 rad steering.](evidence/v5/contactstudy.png)

The right panel shows predicted minus recorded braking travel. Each triangle or square averages a left and right pair. The [case table](evidence/v5/contactstudy.csv) keeps both directions and every prediction. The [summary](evidence/v5/contactstudy.json) reports bias, mean absolute error, root mean square error and maximum absolute error.

## What changed

Each row keeps the previous changes. The four numerical columns give mean absolute errors over the same 50 commands, equally weighted.

| Planar model | Forward position (mm) | Peak speed (mm/s) | Brake travel (mm) | Positive work (J) |
|---|---:|---:|---:|---:|
| Nominal reduced contact settings | 63.45 | 89.17 | 27.17 | 1.002 |
| Set sliding coefficient to 0.30 | 42.77 | 41.85 | 23.10 | 0.106 |
| Remove the separate rolling drag term | 8.69 | 12.56 | 13.74 | 0.084 |
| Use the disk velocity scale of 0.001 m/s | 1.28 | 1.01 | 1.00 | 0.090 |
| Include the 1 ms drive input filter | 1.10 | 0.89 | 0.79 | 0.075 |

The biggest reduction in braking error came from the velocity scale. It sets how quickly contact force builds up near zero slip. The smaller scale slightly **increased** work error before the filter was added. The final model overpredicted positive work in all 50 cases. Both calculations estimate work using torque commands before filtering and positive shaft power only.

These are exploratory comparisons made after inspecting the bench. The order matters because the parameters interact. The study reads settings from the [saved SLX](../models/v5/selene5LunarBench.slx) without fitting coefficients to the recorded trajectories. It uses one reference sweep across five profiles, giving 250 predictions at each step size. There are 50 distinct commands and no independent physical measurements.

## Matching the inputs

The [planar solver](../tools/contactstudy5.py) uses the same six locations, mass, inertias, gravity, lagged load transfer and tangential force law as the [reduced rover](../tools/physics5.py). The actuator interface follows [the bench experiment](../benchStudy5.m).

- Each of the six drives receives the same reference from 0.60 to 1.40 s, then zero until 3.00 s. The servo gain is 0.65 N·m per rad/s with ±0.95 N·m limits. The automatic parking brake is disabled.
- The front and rear steering targets have opposite signs. The middle wheels stay straight. Steering remains active while braking. The planar model limits steering motion to 1.8 rad/s. The bench has torque-driven steering joints.
- The planar model starts at rest at drive onset. The saved final positions include the bench's initial 2 mm drop and associated horizontal drift. In case 1 the initial horizontal offset at onset was about −0.028 mm. Only the time-history comparison subtracts this offset.
- The planar friction magnitude is μN tanh(s/v₀), where s is the two-dimensional slip speed. Nominal values are μ = 0.64, v₀ = 0.075 m/s and rolling coefficient 0.035. The disk profile uses the saved sliding coefficient and critical velocity in this same law. It omits the bench's 0.50 static peak, vertical contact compliance, suspension motion and explicit steering dynamics. Removing rolling drag reflects the lack of a separate rolling resistance block on this bench.

The [tests](../tests/testContactStudy5.py) compare all ten straight nominal pulses with the original scalar rover at the same 1 ms step, disabling only automatic parking. They also check steering symmetry, zero-traction motion, invalid inputs, solver refinement, the full archived predictions and a missing motor signal. The mission controller and its contact defaults are unchanged.

## Two independent checks

**Time resolution.** The tabulated predictions use a 0.10 ms time step. Repeating all profiles at 0.20 ms changed the final disk profile's forward position by at most 0.032 mm and its braking travel by at most 0.040 mm. This checks numerical sensitivity over two resolutions. It gives no bound on surface-model error.

**Angular impulse.** The [first straight trace](evidence/v5/bench-step.csv) contains all six wheel speeds and torque commands. In a planar straight run the longitudinal contact force appears in both the wheel and body equations. Eliminating this force gives an estimate of chassis speed from the motor signals alone.

$$
m R \,\Delta v \simeq
\int_{t_0}^{t} \sum_{i=1}^6 \tau_{i,\mathrm{applied}}\,dt
- I_w \sum_{i=1}^6 \Delta\omega_i .
$$

Here m = 27.2 kg, R = 0.14 m and each wheel has spin inertia 0.00784 kg·m². Assume rest at drive onset, piecewise-linear commands between logged samples, rigid wheel radii and negligible chassis pitch. For a first-order actuator, the applied impulse equals command impulse minus the time constant times the change in filtered torque. Comparing speed magnitudes on a uniform 1 ms grid gives **0.039 mm/s RMS error** with the filter and **0.396 mm/s** without it. The test removes one motor signal to confirm the calculation detects inconsistent telemetry.

This balance uses the recorded wheel and torque signals. The forward simulation above receives only commands and model parameters. For the same straight trace, its final disk profile has a speed RMS error of 0.476 mm/s and displacement RMS error of 0.479 mm on the 0.10 ms grid. Full traces are available for just one of the 50 settled cases.

## Reproduce

Use Python 3.10+ and NumPy from the repository root. The optional figure also needs Matplotlib. The default commands read archived results and write new outputs under `results/v5`.

```sh
python3 tools/contactstudy5.py
python3 -m unittest discover -s tests -p 'testContactStudy5.py' -v
python3 tools/contactstudy5.py --plot
```

To compare a new MATLAB run, follow the [bench reproduction steps](BENCH5.md) and pass `--reference results/v5` to the Python command. Supply the settled `simscape.csv` and `bench-step.csv` from the same run. The tests intentionally compare the checked-in evidence.
