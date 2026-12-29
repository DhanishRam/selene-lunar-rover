"""Audit the complete evaluateV5 exports and write documentation/NATIVE5.md.

Python 3.10+ and NumPy. Reads one complete source directory at a time.
No mission runs, model fitting or policy changes.
"""
import argparse
import csv
import itertools
import math
from collections import Counter
from pathlib import Path
from statistics import mean, median

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
DOC = ROOT / "documentation"
LOCAL = ROOT / "results/v5"
FROZEN = DOC / "evidence/v5"
SEEDS = range(9301, 9326)
SITES = {"Site01": "Connecting ridge", "Site04": "Shackleton rim",
         "Site20": "Mons Mouton", "Site23": "Malapert massif"}
SCENARIOS = ("nominal", "combined")
DETECTORS = ("rule", "tree")
FAULTS = ("wall", "battery", "drift", "blackout", "loss", "slip", "obstacle", "combined")
PLANTS = ("light", "six")
KEYS = ("version", "site", "tile", "plant", "scenario", "detector")
OUTCOMES = ("success", "noLaunch", "abort", "timeout", "offTarget", "collision", "unsafe")
NUMERIC = ("seconds", "Wh", "gapM", "distanceM", "rmseM", "minSupportM",
           "endWheelRadSec", "wallSeconds", "rtf", "maxPitchIMU", "maxRollIMU")
PANELS = {
    "paired": ([4, 5], ["synthetic"], SEEDS, ["light"], SCENARIOS, DETECTORS),
    "lunar": ([5], SITES, range(1, 26), ["light"], ["nominal"], ["rule"]),
    "contact": ([5], SITES, range(1, 26), ["six"], ["nominal"], ["rule"]),
    "faults": ([5], ["Site01"], [13], PLANTS, FAULTS, ["rule"]),
}
METRICS = {"seconds": "Time (s)", "speed": "Speed (m/s)", "Wh": "Energy (Wh)",
           "distanceM": "Path (m)", "rmseM": "Position RMSE (m)"}
DIGITS = {"seconds": 2, "speed": 3, "Wh": 4, "distanceM": 2, "rmseM": 4, "rate": 1}
DRAW_COUNT = 5000
RNG_SEED = 20261229


def check(condition, message):
    if not condition:
        raise ValueError(message)


def load(folder):
    rows = {}
    for name, design in PANELS.items():
        path = folder / f"matlab-{name}.csv"
        expected = set(itertools.product(*design))
        with path.open(encoding="utf-8-sig", newline="") as stream:
            data = list(csv.DictReader(stream))
        check(len(data) == len(expected), f"{path} has {len(data)}/{len(expected)} rows")
        panel = {}
        for i, r in enumerate(data, 2):
            where = f"{path.name}, row {i}"
            r["version"], r["tile"] = int(r["version"]), int(r["tile"])
            key = tuple(r[k] for k in KEYS)
            check(key in expected and key not in panel, f"{where} unmatched or duplicate {key}")
            check(r["outcome"] in OUTCOMES, f"{where} unknown outcome")
            for k in NUMERIC:
                r[k] = float(r[k] or "nan")
            t = r["seconds"]
            check(math.isfinite(t) and t >= 0 and (t == 0) == (r["outcome"] == "noLaunch"),
                  f"{where} inconsistent elapsed time")
            check(math.isfinite(r["Wh"]) and r["Wh"] >= -1e-8, f"{where} invalid energy")
            r["speed"] = r["distanceM"] / t if t else math.nan
            if t:
                check(all(math.isfinite(r[k]) for k in METRICS), f"{where} missing motion metrics")
                if r["plant"] == "six":
                    check(math.isfinite(r["minSupportM"]), f"{where} no support trace")
            if success(r):
                check(r["endWheelRadSec"] < .01 and r["Wh"] <= .675 + 1e-8 and
                      t <= (165 if r["plant"] == "light" else 210),
                      f"{where} successful row conflicts with terminal criteria")
            panel[key] = r
        rows[name] = panel
    return rows


def success(r):
    return r["outcome"] == "success"


def num(val, key, signed=False):
    if not math.isfinite(val):
        return "n/a"
    if round(val, DIGITS[key]) == 0:
        return f"{0:.{DIGITS[key]}f}"
    return format(val, ("+" if signed else "") + "." + str(DIGITS[key]) + "f").replace("-", "−")


def tally(records):
    counts = Counter(r["outcome"] for r in records)
    return [len(records)] + [counts[s] for s in OUTCOMES]


def reasons(records):
    counts = Counter((r["outcome"], r["reason"]) for r in records if not success(r))
    return ", ".join(f"{state} ({reason or 'unspecified'}) × {n}"
                     for (state, reason), n in sorted(counts.items())) or "none"


def counts(pairs):
    freq = Counter((success(a), success(b)) for a, b in pairs)
    return [len(pairs)] + [freq[k] for k in ((True, True), (True, False), (False, True), (False, False))]


def common(pairs):
    return [(a, b) for a, b in pairs if success(a) and success(b)]


def contrasts(pairs, indices=None):
    """Resample seed clusters, retaining all assigned conditions and detectors.

    A common-success contrast is a ratio of sums. Regenerate its denominator
    in each bootstrap draw. A replicate with no common successes is undefined.
    """
    both = common(pairs)
    for metric in ("rate", *METRICS):
        rate = metric == "rate"
        subset = pairs if rate else both
        values = [[], []]
        by_seed = np.zeros((len(SEEDS), 2))
        for a, b in subset:
            x, y = (100 * success(a), 100 * success(b)) if rate else (a[metric], b[metric])
            values[0].append(x)
            values[1].append(y)
            if indices is not None:
                check(a["tile"] == b["tile"], "seed mismatch")
                by_seed[a["tile"] - SEEDS.start] += [y - x, 1]
        av = [mean(v) if v else math.nan for v in values]
        line = ["Success (%)" if rate else METRICS[metric], len(subset),
                num(av[0], metric), num(av[1], metric), num(av[1] - av[0], metric, True)]
        if indices is not None:
            boot = by_seed[indices].sum(axis=1)
            valid = boot[boot[:, 1] > 0]
            if len(valid):
                dist = valid[:, 0] / valid[:, 1]
                interval = " to ".join(num(q, metric, True) for q in np.quantile(dist, [.025, .975]))
            else:
                interval = "n/a"
            line += [interval, len(valid)]
        yield line


def report(data):
    out = []

    def paragraph(msg):
        out.extend([msg, ""])

    def table(labels, body):
        def fmt(row):
            check(len(row) == len(labels), f"uneven table {row}")
            return "| " + " | ".join(str(x).replace("|", "&#124;") for x in row) + " |"
        out.extend([fmt(labels), fmt(["---"] * len(labels))])
        out.extend(fmt(row) for row in body)
        out.append("")

    raw = data["paired"]
    synthetic = {(c, d): [(raw[4, "synthetic", s, "light", c, d],
                           raw[5, "synthetic", s, "light", c, d]) for s in SEEDS]
                 for c in SCENARIOS for d in DETECTORS}
    pairs = [p for group in synthetic.values() for p in group]
    sites = {site: [(data["lunar"][5, site, i, "light", "nominal", "rule"],
                    data["contact"][5, site, i, "six", "nominal", "rule"]) for i in range(1, 26)]
             for site in SITES}
    windows = [p for group in sites.values() for p in group]
    older, newer = zip(*pairs)
    light, six = zip(*windows)
    n, both, lost, gained, _ = counts(pairs)
    draws = np.random.default_rng(RNG_SEED).integers(len(SEEDS), size=(DRAW_COUNT, len(SEEDS)))
    outcomes = ["Assigned", "Success", "No launch", "Abort", "Timeout", "Off target", "Collision", "Unsafe"]
    comparison = ["Measure", "Pairs", "v4", "v5", "v5 minus v4", "95% interval", "Valid draws"]

    paragraph("# Native MATLAB mission results")
    paragraph(f"**v4 succeeded on {both + lost} of {n} synthetic assignments and v5 on "
              f"{both + gained} of {n}.** Both succeeded on {both} assignments. On 100 lunar windows, "
              f"v5 succeeded on {sum(map(success, light))} with the light model and "
              f"{sum(map(success, six))} with six contacts.")
    def describe(group, label):
        subset = common(group)
        if not subset:
            return
        dt, dv, de, _, dr = [mean(b[k] - a[k] for a, b in subset) for k in METRICS]
        def change(x, places):
            if not x:
                return "changed by less than " + str(10**-places)
            return ("rose by " if x > 0 else "fell by ") + format(abs(x), f".{places}f")
        paragraph(f"Across {len(subset)} shared successes {label}, mean speed {change(dv, 3)} m/s "
                  f"and travel time {change(dt, 2)} s. Mean energy use {change(de, 4)} Wh "
                  f"and mean position RMSE {change(dr, 4)} m.")
    paragraph("The 416 assignments comprise 200 paired synthetic runs, 200 lunar runs and 16 separate "
              "fault tests. These are native MATLAB missions. The [portable navigation campaign](NAV5.md), "
              "[standalone braking cases](PHYSICS5.md) and [robotics tests](ROS5.md) have separate denominators.")

    paragraph("## How the simulator scores a mission")
    paragraph("Success requires a stopped arrival within 1 m of the goal, at least 10% battery reserve "
              "and compliance with the deadline. Six-contact runs also require a positive minimum support "
              "margin and a parked final state. The simulator labels a missing initial route as no launch "
              "with zero motion ticks. An abort can be a correct protective response, but it still counts "
              "against mission completion. The unsafe label can override an earlier outcome in the six-contact model.")
    table(["Mission group", *outcomes], [[name, *tally(rows)] for name, rows in (
        ("Synthetic v4", older), ("Synthetic v5", newer), ("Lunar light", light),
        ("Lunar six-contact", six), ("Fault tests", list(data["faults"].values())))])
    paragraph("Travel metrics below use **only pairs in which both runs succeeded**. Each run contributes "
              "one observation. Speed is horizontal path length divided by total simulated time, including "
              "waits and braking. Energy is the change in stored watt-hours. Position error is the mean "
              "of each run’s planar root mean square error. Success differences use all assignments and "
              "are expressed in percentage points.")

    paragraph("## Synthetic comparison on the same maps")
    paragraph("Each of the 25 seeds from 9301 through 9325 appears under two scenarios and two detector "
              "settings in each version. Both versions use the light model and a 0.1 s landmark delay. "
              "v5 adds a slope penalty, a speed cap and sensor, tilt and scan checks. The comparison "
              "measures the combined change. It cannot isolate the effect of the slope penalty.")
    table(["Scenario", "Detector", "Pairs", "Both succeeded", "v4 only", "v5 only", "Neither"],
          [[c, d, *counts(group)] for (c, d), group in synthetic.items()])
    describe(pairs, "when switching from v4 to v5")
    table(comparison, contrasts(pairs, draws))
    paragraph(f"The paired percentile bootstrap draws 25 seed identifiers with replacement {DRAW_COUNT:,} "
              f"times using NumPy seed {RNG_SEED}. Every draw keeps the two scenarios, detector settings "
              "and versions together. The denominator for each travel metric is the number of common successes "
              "in that draw. Empty draws are undefined. The intervals describe sampling across these synthetic "
              "seeds. They omit model uncertainty and do not establish equivalence, even if an interval collapses to zero.")
    for v, rows in ((4, older), (5, newer)):
        other = [r for r in rows if v != 5 or r["reason"] != "tilt limit"]
        if reasons(other) != "none":
            paragraph(f"The v{v} log records {reasons(other)}.")

    tilt = [r for r in newer if r["outcome"] == "abort" and r["reason"] == "tilt limit"]
    if tilt:
        bad_seeds = " and ".join(str(i) for i in sorted({r["tile"] for r in tilt}))
        rolls = [r["maxRollIMU"] for r in tilt]
        paragraph(f"The v5 tilt check stopped {len(tilt)} runs on seeds {bad_seeds}. "
                  f"Their simulated peak roll ranged from {min(rolls):.2f}° to {max(rolls):.2f}°. "
                  "The [guidance check](../+v5/guidance.m) triggers at 23° of measured tilt or an "
                  "insufficient support reserve. Counting both detectors separately would overstate "
                  "the number of independent terrain failures. v4 has no corresponding IMU peak "
                  "in this export, so its arrivals cannot establish that it traversed those slopes safely.")

    paragraph("### Travel differences by scenario")
    paragraph("Each row gives v5 minus v4 for common successes. The combined case includes a traction "
              "disturbance, temporary loss of landmark fixes and obstacle sensing.")
    table(["Scenario", "Detector", "Both succeeded", *METRICS.values()],
          [[c, d, len(common(group)), *[r[4] for r in list(contrasts(group))[1:]]]
           for (c, d), group in synthetic.items()])

    paragraph("### Fixed rule and guarded tree")
    paragraph("For each version, the rule and tree use matched seeds and scenarios. The tree setting requests "
              "the frozen v3 model with an onset guard. The controller can fall back to the rule if the model "
              "is invalid. The exports record the requested setting and omit the fallback flag. These are "
              "closed-loop mission results. They cannot measure detector precision or recall.")
    detector_rows, detector_metrics = [], []
    for v in (4, 5):
        grouped = []
        for c in SCENARIOS:
            group = [(raw[v, "synthetic", s, "light", c, "rule"],
                      raw[v, "synthetic", s, "light", c, "tree"]) for s in SEEDS]
            grouped.extend(group)
            detector_rows.append([f"v{v}", c, *counts(group)])
        detector_metrics.extend([[f"v{v}", *row] for row in list(contrasts(grouped, draws))[:4]])
    table(["Version", "Scenario", "Pairs", "Both succeeded", "Rule only", "Tree only", "Neither"], detector_rows)
    table(["Version", "Measure", "Pairs", "Rule", "Tree", "Tree minus rule", "95% interval", "Valid draws"],
          detector_metrics)

    def spans_zero(row):
        if row[-2] == "n/a":
            return False
        lo, hi = row[-2].replace("−", "-").split(" to ")
        return float(lo) <= 0 <= float(hi)

    if (all(row[4] == row[5] == 0 for row in detector_rows)
            and all(spans_zero(row) for row in detector_metrics if row[1] in ("Time (s)", "Energy (Wh)"))):
        paragraph("The detector settings produced identical success decisions. The paired time and energy "
                  "intervals include zero for both versions, so the trials offer little evidence "
                  "that changing the detector improves efficiency on these maps.")

    paragraph("## Lunar terrain and the six-contact profile")
    paragraph("Both v5 profiles use the rule detector on the same fixed windows. The [elevation grids](LUNAR5.md) provide terrain heights. Friction, beacons and injected obstacles are synthetic. The light profile has a "
              "0.86 m/s speed setting and a 165 s deadline. The six-contact profile uses 0.48 m/s, a 210 s "
              "deadline, a different braking setting and a stricter parking check. It integrates six wheel "
              "speeds and planar body motion with quasi-static terrain support. These are bundled profile "
              "differences. The results do not quantify the accuracy of the physical model or a Simscape solve.")
    site_rows = []
    for site, group in sites.items():
        for j, label in enumerate(("Light", "Six-contact")):
            rows = [p[j] for p in group]
            site_rows.append([SITES[site], label, *tally(rows)])
    table(["Region", "Profile", *outcomes], site_rows)
    table(["Region", "Pairs", "Both succeeded", "Light only", "Six-contact only", "Neither"],
          [[SITES[site], *counts(group)] for site, group in sites.items()] + [["All", *counts(windows)]])
    table(["Measure", "Pairs", "Light", "Six-contact", "Six-contact minus light"], contrasts(windows))
    describe(windows, "when switching from light to six contacts")
    if all(a["outcome"] == b["outcome"] for a, b in windows):
        paragraph("Both profiles made the same launch decisions and recorded identical terminal outcomes. "
                  "Matching success counts therefore conceal the time and energy differences among the "
                  "routes they accepted.")

    paragraph("### Variation across regions")
    paragraph("Connecting ridge and Shackleton rim were development regions. Mons Mouton and Malapert "
              "massif were held out in the [original protocol](PROTOCOL5.md). Prior portable results for these "
              "regions were available before this analysis. Windows share geography within each region. "
              "The four site counts and the following sensitivity check describe that variation without "
              "treating 100 windows as 100 independent regions.")
    sensitivity = []
    for region, group in [("Development", windows[:50]), ("Held out", windows[50:])] + [
            ("Omit " + SITES[key], [p for k, group in sites.items() if k != key for p in group])
            for key in sites]:
        a, b = zip(*group)
        metrics = list(contrasts(group))
        sensitivity.append([region, len(group), sum(map(success, a)), sum(map(success, b)),
                            len(common(group)), metrics[1][4], metrics[3][4]])
    table(["Windows used", "Per profile", "Light successes", "Six-contact successes", "Both succeeded",
           "Time change (s)", "Energy change (Wh)"], sensitivity)
    paragraph("Time and energy changes use six contacts minus light on shared successes. Omitting "
              "one region at a time checks how strongly each site influences those estimates. "
              "These ranges are descriptive. Only two held-out regions are available.")

    paragraph("### What the solver recorded")
    runtime = []
    for label, rows in (("Light", light), ("Six-contact", six)):
        moving = [r for r in rows if r["seconds"] > 0]
        def statistic(key, fn, digits):
            values = [r[key] for r in moving if math.isfinite(r[key])]
            return f"{fn(values):.{digits}f}" if values else "n/a"
        runtime.append([label, len(moving), statistic("wallSeconds", median, 3), statistic("rtf", median, 2),
                        statistic("maxPitchIMU", max, 2), statistic("maxRollIMU", max, 2),
                        statistic("minSupportM", min, 3), sum(r["gapM"] <= 0 for r in moving)])
    table(["Profile", "Launched", "Median wall time (s)", "Median real-time factor", "Peak pitch (°)",
           "Peak roll (°)", "Min support (m)", "Nonpositive gaps"], runtime)
    paragraph("This table includes every launched run, including unsuccessful ones. Real-time factor is "
              "simulated duration divided by measured wall time on the test machine. The tilt peaks use "
              "simulated IMU samples. Only the six-contact model reports support margin. Gap counts use "
              "the logged obstacle clearance independently of the final outcome label.")

    paragraph("## Fault responses on one development window")
    paragraph("Each fault was applied once per profile on Connecting ridge, window 13. The eight rows "
              "are scenarios on one map. They cannot estimate a fault rate. The battery injection caps "
              "charge at 14%, so battery depletion in that scenario includes the imposed change.")
    def status(r):
        return f"{r['outcome']} ({r['reason'] or 'unspecified'})"
    fault_rows = []
    for fault in FAULTS:
        a, b = [data["faults"][5, "Site01", 13, p, fault, "rule"] for p in PLANTS]
        fault_rows.append([fault, status(a), num(a["seconds"], "seconds"), status(b), num(b["seconds"], "seconds")])
    table(["Injection", "Light outcome and reason", "Time (s)", "Six-contact outcome and reason", "Time (s)"],
          fault_rows)

    disagreement = [row[0] for row in fault_rows if row[1] != row[3]]
    if disagreement:
        paragraph("The profiles responded differently in the " + " and ".join(disagreement) +
                  " scenario. The log identifies the controller’s reason for stopping "
                  "but cannot diagnose the underlying physical cause.")

    paragraph("## What to test next")
    paragraph("A useful follow-up would vary the speed cap and slope penalty independently on new maps "
              "while keeping the plant and deadline fixed. Replaying the combined fault with time-aligned "
              "gyro, wheel and ground-speed traces would help distinguish sensor disagreement from slip "
              "during a turn. The current mission summaries cannot resolve that question.")

    paragraph("## Reproduce the tables")
    paragraph("Run the four [MATLAB evaluation groups](../evaluateV5.m) from the repository root. "
              "The analysis checks each expected assignment key exactly once and refuses partial panels.")
    paragraph('''```matlab
runStudy5(["lunar" "contact" "paired" "faults"])
```''')
    paragraph("Run the [analysis script](../tools/native5.py) with Python 3.10 or later and NumPy. "
              "Use the archived exports to reproduce this report without running MATLAB.")
    paragraph('''```sh
python3 tools/native5.py --source documentation/evidence/v5
```''')
    paragraph(" · ".join(f"[{name.capitalize()} data](evidence/v5/matlab-{name}.csv)" for name in PANELS))
    return "\n".join(out)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, help="Directory containing all four MATLAB CSVs")
    args = parser.parse_args()
    folder = args.source or (LOCAL if any(LOCAL.glob("matlab-*.csv")) else FROZEN)
    try:
        result = report(load(folder))
    except (OSError, ValueError, KeyError) as exc:
        parser.error(str(exc))
    (DOC / "NATIVE5.md").write_text(result, encoding="utf-8")
    print(f"Wrote NATIVE5.md from 416 assignments in {folder}")


if __name__ == "__main__":
    main()
