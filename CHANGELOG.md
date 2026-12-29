# Release history

## SELENE 5.0 · 29 December 2026

This public source snapshot includes the v5 models and evaluation data along with baseline reports from earlier development versions. Historical commit IDs in the engineering notes refer to the original development checkout.

- Separated speed limits from route selection on 200 fresh synthetic maps. Added paired intervals, reproducible route fingerprints and a regression for the lone missed deadline.
- Compared five planar contact profiles with 50 Multibody commands. Trained and evaluated a wheel-spin classifier on independent simulated drives. Added a C++17 streaming implementation, MATLAB reference and the stronger corrected baseline.
- Fixed the battery cutoff, stopped-command replay and sensor timestamp handling in the ROS companion. Added a portable verification command and local GitHub snapshot builder.
- Added 100 registered lunar elevation windows, spot counts and uncertainty layers with reproducible extraction, georeferencing and checksum tests.
- Extended the mission engine with survey costs, tilt and scan limits, 100 ms delayed landmarks, display-only telemetry and an optional six-wheel dynamics solver. Added interactive MATLAB Mission Control and a separate offline player.
- Added a shared rover description, Simulink feedback model, floating Multibody drive bench, MATLAB ROS 2 transport and an Ubuntu Jazzy workspace with a separate launch workflow.
- Preserved poor outcomes, including the original load timing failure, two cold-start watchdog events, four synthetic tilt aborts and five low-traction braking failures.
- Added paired studies, an independent archive audit, research report, presentation, videos, architecture diagrams and a technical walkthrough. See the [verification record](documentation/VERIFICATION5.md) for scope.

## SELENE 4.0 · historical baseline

[Original release notes and demonstration](README-v4.md). The release combined incremental directional planning, delayed corrections, adaptive obstacle clearance and the portable detector. Its original evaluations, code paths, presentations and fixtures remain available.

## Earlier studies

The [v3 evaluation](documentation/V3-RESULTS.md) and original version-specific tests preserve prior detector and drive work. The 3,400-assignment ML study is historical evidence and contributes no runs to the v5 sample size.
