# Developing SELENE

## Version 5

Read the [installation and test guide](documentation/INSTALL5.md) and the [experimental protocol](documentation/PROTOCOL5.md). Preserve old outcome rows and add tests whenever changing a sensor contract, controller or model. Do not use Sites 20 and 23 for tuning. Use new held-out regions if the method changes. Keep source rasters outside Git. Document software versions, units, solver tolerances, model assumptions and the precise population behind any metric.

On a clean checkout, run `python3 packageReleases.py` to create the v5 ZIP, checksum and offline HTML in `dist`. It validates archived relative links and includes committed files only. The [ROS workflow](.github/workflows/ros5.yml) is separate. Check the [workflow history](https://github.com/DhanishRam/selene-lunar-rover/actions) for current results.

## Historical v4 procedures

Open the repository root in a writable folder in MATLAB. Use `runSmoke` for the headless checks. Run `runTests()`, `runV3Tests()` and `runV4Tests()` after changing the dashboard, models or mission engine. Simulink is needed for T30. Log a failure with the MATLAB release, seed, sensor noise seed, scenario, detector, events and first differing tick. The [dashboard guide](documentation/DASHBOARD.md) explains how to save a configuration.

If you use the current evaluation results to improve the model, reserve fresh maps for the next evaluation. Keep the current CSV files as historical evidence. Write new outputs under a separate folder, explain the intended comparison before testing and record failed trials alongside successful ones. See the [v4 protocol](documentation/V4-PROTOCOL.md) and [v3 protocol](documentation/V3-PROTOCOL.md).

## Repository checks

The [GitHub Actions workflow](.github/workflows/matlab.yml) runs `runSmoke` on Linux for pushes, pull requests and manual runs. It uses the MathWorks [setup](https://github.com/matlab-actions/setup-matlab) and [command](https://github.com/matlab-actions/run-command) actions. A private repository needs an eligible MATLAB batch licence token in the Actions secret `MLM_LICENSE_TOKEN`. Never commit a licence file or a token. The workflow excludes UI and Simulink tests. A second job builds the C++17 detector, runs CTest, audits the paired evidence with Python, checks the viewer scripts and builds the ZIP.

To regenerate the technical brief, use `python3 tools/report4.py` with ReportLab. The optional film build uses `python3 tools/film4.py` on macOS with NumPy, SciPy, Pillow and the Swift compiler. Both read recorded data and write to `documentation/`.

The project owner has not selected a distribution licence. Check the [contribution and data notes](AI_USAGE.md) before external distribution.
