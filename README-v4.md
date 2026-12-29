# SELENE 4.0 · Autonomous rover navigation

On map 6111, a rover kept turning back toward grid points it had already passed. It ran out of time at 165 seconds. With the same terrain, sensors, battery and speed limits, SELENE 4 reached the goal in **116.45 seconds**.

[Technical brief](documentation/SELENE-4.0-report.pdf) · [Video walkthrough](documentation/selene4.mp4) · [Results and limitations](documentation/V4-RESULTS.md) · [C++17 detector](portable/README.md)

![SELENE replay showing the rover planning its second detour around newly discovered cells on seed 6111](documentation/replay4.png)

## Try it in a browser

Download or clone the repository and open [docs/index.html](docs/index.html) locally. No installation or server is needed. Select **V4 · Two detours** and **V3 · Original timeout** to compare the same mission. Use **Space** for playback, the arrow keys for individual samples, and the event list to jump to a decision.

The viewer plays four recorded simulations. MATLAB runs the live controller and accepts fault injections.

## Results on 100 new maps

Each map contributed six paired missions. The two versions shared the map, detector, sensor noise, fault schedule and budgets. The controller was frozen before the v4 evaluation. [Evaluation plan](documentation/V4-PROTOCOL.md) · [V3 assignments](documentation/evidence/v4/fresh-v3.csv) · [V4 assignments](documentation/evidence/v4/fresh-v4.csv)

| Metric | V3 | V4 |
|---|---:|---:|
| Arrivals | 580 / 600 | **600 / 600** |
| Timeouts | 18 | **0** |
| Aborts or off-target stops | 2 | **0** |
| Collisions or unsafe restarts | 0 | 0 |
| Drives below the 0.16 m margin | 1 | **0** |
| Minimum physical separation | 0.152 m | **0.925 m** |
| Mean time on the 580 common arrivals | 107.03 s | **86.76 s** |
| Mean battery use on the same 580 pairs | 0.3383 Wh | **0.2910 Wh** |

V4 saved an average of **20.27 s and 14.0% of energy** on pairs that both versions finished. It also completed all 144 earlier regression drives, including five previous timeouts. The two studies are reported separately.

These are planar simulations on deliberately feasible synthetic terrain. The study does not establish flight readiness or a success probability on lunar soil.

## What runs onboard in the simulation

| Subsystem | Implementation | Evidence |
|---|---|---|
| Route planning | [Directional cost-to-go updates](+v4/energyRoute.m) preserve usable work across obstacle scans. Turn costs account for the 0.30 rad/s limit and simultaneous translation. | [Independent Dijkstra checks and energy forecasts](documentation/ENERGY4.md) |
| Localization | [Timestamped extended Kalman filter](+v4/estimate.m) corrects the state at measurement time, then replays up to two seconds of motion. | [Five delay levels on identical sensor histories](documentation/ESTIMATION4.md) |
| Recovery | [Steering and protective stops](+v4/control.m) use estimated position uncertainty, stopping distance and the remaining energy budget. | [Fault and regression tests](tests/checkNavigation4.m) |
| Slip detection | The fixed rule remains the default. The optional [tree and onset check](documentation/V3-RESULTS.md) also run as a fixed-memory [C++17 component](portable/slip_detector.hpp). | [838 decisions compared with MATLAB](portable/README.md) |
| Drive models | MATLAB integrates the mission. Two Simulink models check motion and wheel commands independently. | [Nine drive comparisons](documentation/DYNAMICS.md) |

The live search uses incremental reverse Bellman updates on position and heading. [D* Lite, A* and Dijkstra](documentation/PLANNERS.md) also have a separate comparison on the reference grid.

## Run a mission

Tested locally with MATLAB R2026b Update 3 on Apple silicon. Open the project root as the current folder. Base MATLAB supports the mission, viewer export and headless tests. Simulink is required for T30. Only tree fitting requires Statistics and Machine Learning Toolbox.

```matlab
c = selene4Config(6111,'combined','tree','varied');
app = runDemo(c);                    % Press Run to begin
q = runMission(c);                   % Same case without the UI
disp(q.summary)
disp(struct2table(q.search))
```

Use `runDemo` for a classic map, or `runDemo(selene4Config())` for the varied challenge with fixed rules. [Dashboard guide](documentation/DASHBOARD.md) · [Demo walkthrough](documentation/INTERVIEW.md)

## Verify independently

From a terminal with Python 3, CMake and a C++17 compiler, run the evidence audit and detector tests. Neither step needs MATLAB.

```sh
python3 tools/audit_v4.py
cmake -S portable -B build
cmake --build build
ctest --test-dir build --output-on-failure
```

| In MATLAB | What it checks |
|---|---|
| `runSmoke` | 77 original headless checks plus the v3 and v4 headless suites |
| `runTests(); runV3Tests(); runV4Tests()` | All 88 original tests, Simulink, dashboards and both extension suites |
| `evaluateV4('regression')` | Rebuild the 24-map regression comparison |
| `evaluateV4('fresh')` | Rebuild all 1,200 paired assignments on 100 new maps |
| `buildReplays4()` | Refresh the four browser recordings from the mission engine |

The [CI workflow](.github/workflows/matlab.yml) separates MATLAB checks from the portable tests. [Local test log](documentation/evidence/v4/checks-88.csv) · [Build and release guide](CONTRIBUTING.md) · [Data dictionary](documentation/DATA.md)

## Earlier studies and provenance

[3,000 original missions](documentation/REPORT.md) · [400-drive v2 study](documentation/LEARNING.md) · [Why the classifier failed](documentation/V3-RESULTS.md) · [Build history](documentation/BUILD_STATUS.md)

This AI-assisted educational project ships compact evidence and portable model fixtures. The full original checkpoints and films remain in the earlier local archives. [Contributions and data rights](AI_USAGE.md) are documented. No redistribution licence has been selected.
