# What changes when route cost and driving speed are separated?

## Protocol fixed before execution

The original comparison switched both A* cost and travel speed. On the accepted lunar windows all paths were straight. The reported energy difference cannot identify an effect of changing route alone.

Use 200 consecutive, previously unused synthetic terrain IDs 15001–15200 from the portable [navigation harness](../tools/nav5.py). No screening, retries, hyperparameter changes or use of the held-out lunar sites. The two obstacle columns in the generator create opportunities for detours. Report how often the ordered A* cells actually differ on jointly routable maps. Identical routes stay in the analysis. Reuse each map, noise stream, slip schedule, initial state, time limit, inflated obstacles, follower and detector across four assignments. Alternate execution order by ID parity.

| Cell | A* cost | Speed limit |
|---|---|---|
| A | Distance | 0.66 m/s |
| B | Distance | Existing local grade cap |
| C | Grade and climbing work | 0.66 m/s |
| D | Grade and climbing work | Existing local grade cap |

Count all outcomes over all 200 maps per cell. Primary endpoint is mean Wh consumed on maps where **all four** arrive. Secondary endpoints are elapsed seconds, maximum absolute body-axis tilt (larger of peak absolute pitch and roll), and the conservative clearance estimate in metres. Also evaluate arrival rate differences on **all assignments**, including refusals. Compare routing via ((C−A)+(D−B))/2, speed via ((B−A)+(D−C))/2 and interaction via (D−C)−(B−A). Report simple differences too. Use paired percentile intervals with 5,000 map bootstrap replicates, RNG seed 55205 reset per endpoint. Secondary intervals are descriptive, without multiplicity correction. Report the complete-case denominator and all exclusions. No extrapolation to other terrain generators, real lunar traction or native MATLAB hardware.

Do not use this comparison to change the shipped controller. The synthetic plant and grade cost both assume positive uphill work. A benefit here would need independent validation.

## Results on 200 synthetic maps

![Paired energy effects and example planned paths on map 15001](evidence/v5/factorial.png)

The four policies agreed on the 11 maps that had no route. The routes differed on 187 of the 189 feasible maps. Of 800 assignments, 755 arrived, 44 refused to launch and one reached the deadline. On map 15050 the grade route with a speed cap stopped 3.77 m short at 165 s. The other three combinations arrived on that map.

| Configuration | Arrived / assigned | Mean Wh | Time (s) | Peak tilt (°) | Clearance (m) |
|---|---:|---:|---:|---:|---:|
| A · Distance | 189 / 200 | 0.30427 | 92.00 | 11.50 | 1.086 |
| B · Distance, capped | 189 / 200 | 0.32875 | 103.04 | 11.50 | 1.082 |
| C · Grade | 189 / 200 | 0.30097 | 92.56 | 10.03 | 1.063 |
| D · Grade, capped | 188 / 200 | 0.32140 | 101.76 | 10.03 | 1.058 |

The four means in each continuous column use exactly the same 188 maps. The next table gives the signed changes and paired 95% bootstrap intervals. One mWh is 0.001 Wh.

| Endpoint | Grade cost | Speed cap | Interaction |
|---|---:|---:|---:|
| Energy (mWh) | −5.33 [−8.65, −1.96] | +22.45 [21.58, 23.34] | −4.06 [−4.85, −3.32] |
| Time (s) | −0.36 [−1.75, 1.12] | +10.12 [9.73, 10.51] | −1.84 [−2.19, −1.52] |
| Peak tilt (°) | −1.476 [−1.745, −1.218] | +0.0004 [−0.0009, 0.0019] | +0.0004 [−0.0025, 0.0033] |
| Clearance (mm) | −22.95 [−31.87, −13.47] | −4.40 [−6.16, −2.63] | −1.01 [−3.90, 1.85] |
| Arrival (percentage points, 200 maps) | −0.25 [−0.75, 0] | −0.25 [−0.75, 0] | −0.50 [−1.50, 0] |

**The time penalty explains most of the speed cap's energy cost.** The plant draws 8 W even at rest. The extra 10.12 seconds cost 22.48 mWh at that constant load, almost the entire net difference. Switching both settings together costs 17.13 mWh [13.91, 20.34]. Grade routing reduced peak tilt at the expense of 23 mm of clearance. Clearance is a conservative bound on the swept disc, sensitive to track sampling.

At nominal speed, the energy contrast C−A is −3.30 mWh [−6.67, +0.16]. With the cap, D−B is −7.36 mWh [−10.69, −4.08]. The interaction matters. A universal energy saving from rerouting alone is unsupported. Tilt comes from local terrain gradients and heading, with no dynamic suspension roll. This model has limited ability to show how slower driving changes body attitude.

## Reproduction

Run from the repository root with NumPy. Simulation also needs a C++17 compiler.

```sh
python3 tools/factorial5.py --check
python3 tools/factorial5.py
python3 -m unittest discover -s tests -p 'testFactorial5.py' -v
```

To rebuild the plot from the archived table, run `python3 tools/figure5.py` with Matplotlib installed. The first command above recomputes the [summary](evidence/v5/factorial.json) from the [800 records](evidence/v5/factorial.csv). The second writes fresh files to `results/v5/factorial`. The tests rebuild all route fingerprints and replay all four controls on the missed-deadline map. Each fingerprint is SHA-256 over the ordered unsigned x,y cell bytes. No route has an empty fingerprint except a refusal. The original [combined comparison](NAV5.md) uses the same defaults as before. Separate seeds and different geography prevent direct pooling with this experiment.
