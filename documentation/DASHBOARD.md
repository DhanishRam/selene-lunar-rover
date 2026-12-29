# SELENE Mission Control

From the project root in MATLAB R2026b, enter `app = runDemo();`. The app opens at tick zero on the v4 combined scenario on classic terrain, seed 901, with the fixed rule. Allow room for a 1230 × 780 window. The first launch builds the mission log before playback.

![Guarded tree driving the varied map on seed 6111](dashboard-v4.png)

For the example above run `app = runDemo(selene4Config(6111,'combined','tree','varied'));`. On the varied map, barriers enter the log one cell at a time as the rover approaches. Select **tree** to run the sensor-based model with the onset check. **TREE + GUARD** identifies this mode. A missing model shows **RULE FALLBACK**. Legacy replays show **LEGACY TREE**.

## A short demonstration

1. Select **Run**. The controller slows for slip and later waits for consistent landmark fixes. The newest action appears first in **Rover decisions**.
2. After 36 simulated seconds, pause and inspect the detour. The dashed line is the current plan. Coral squares show occupied locations, including the obstruction once sensed. The mint arrow indicates estimated heading. **Step** advances 0.05 seconds, even from a running state.
3. Select **Show truth**. The gold track reveals only the elapsed part of the simulated trajectory. Toggle it off to return to the estimator view. The lilac outline is the Gaussian 95% position ellipse at map scale. The telemetry panel gives its major radius in metres.
4. Select **nominal**, which starts a new run. Run briefly, pause, choose **Hide landmarks**, then step. Compare the timestamped request with the later rover response. Choose **Restore landmarks** before recovery times out. Use **Replay** to repeat the same seed and recorded requests.
5. **Reset** clears the operator requests and truth overlay. Run again and select **Battery to 14%** early in the drive to demonstrate an energy stop. **Run** cannot restart a completed or aborted drive.

Changing the scenario, seed or terrain resets the mission. Switching only the detector in v4 preserves custom timing, battery settings and scripted events. **Reset** preserves loaded settings and clears operator inputs. Seed values are integers from 0 to 3,303,820 so that all nine sensor noise streams have valid 32-bit seeds.

A request takes effect on the next tick. A paused run remains paused until **Step** or **Run**. Classic missions support one panel. Varied obstacle and combined missions already contain two hidden barriers, so **Add obstacle** logs the request without adding another. A scripted wall takes priority if it coincides with a manual obstacle. Use **nominal** for a single manual deployment. Slip and gyro assign persistent extra slip and bias. Repeating the same request retains the same setting. Lowering the battery caps the current charge.

## How playback works

`runMission` produces the complete deterministic log. The timer displays four ticks per update, with a minimum 100 ms between callbacks. Rendering can slow playback without changing the simulated timeline. A manual injection appends a timestamped event, recomputes the mission, and preserves the playback index. Requests may briefly pause playback during recomputation. The map, instruments, decision history and request list use elapsed observations only. In v4 the landmark age is measured from acquisition, including delivery delay. **MARGIN** is the 0.16 m clearance target plus the major radius of the estimated 95% position ellipse. **ROUTE REPAIRS** counts replans after the initial route. No click writes to the rover policy.

To retain the current scripted timeline across sessions, use the configuration below. The full log in MATLAB includes future data, while the dashboard shows the elapsed prefix.

```matlab
c = app.Console.Log.config;
save('myTraverse.mat','c');
% Later, with an open app
saved = load('myTraverse.mat','c');
app.Console.loadMission(saved.c);
```

## Edit and verify

Open `missionControl/SeleneDashboard.mlapp` in App Designer to edit its window, host panel and startup callback. Design View shows the **Station** panel. Its contents are built at runtime by `missionControl/SeleneConsole.m`, which contains the controls, graphics and playback callbacks. Edit that file for instrument changes.

The app is checked in. To rebuild it, close the app, run `setupSelene`, then `buildDashboard`. The generator uses R2026b internal App Designer services and overwrites the host from `SeleneDashboard.m.txt`. Preserve any direct App Designer edits in the template and generator before rebuilding. The generator loads the design through the editor import service and checks for component errors.

Run `runTests(61:70)` to exercise playback, the six injection buttons, the truth overlay, ellipse geometry, event order and headless agreement. Run `setupSelene; checkConsole3()` for the selectors, cumulative scans, reset, fallback and legacy replay. Run `checkConsole4()` for the v4 display and detector changes. These checks instantiate the native app and call its UI callbacks directly.

To reproduce the screenshot from a fresh launch, use the following commands.

```matlab
app = runDemo(selene4Config(6111,'combined','tree','varied'));
app.Console.advance(1675);
app.Console.reveal(true);
drawnow
exportapp(app.UIFigure,fullfile(tempdir,'dashboard-v4.png'));
delete(app)
```
