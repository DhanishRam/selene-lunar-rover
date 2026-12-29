"""Verify the v4 mission ledger and recompute the paired report, with Python alone."""
from collections import Counter, defaultdict
from itertools import product
from math import isfinite, isclose
from pathlib import Path
from random import Random
from statistics import mean, median
import argparse
import csv
import json

BASE = Path(__file__).resolve().parents[1] / "documentation" / "evidence" / "v4"
SEEDS = {"regression": [*range(6101, 6113), *range(6201, 6213)],
         "fresh": list(range(7401, 7501))}
SCENARIOS = ["obstacle", "combined", "delayed"]
DETECTORS = ["rule", "tree"]


def require(ok, msg):
    if not ok:
        raise ValueError(msg)


def load(folder, split, version):
    path = folder / f"{split}-v{version}.csv"
    records = {}
    with path.open(encoding="utf-8", newline="") as f:
        for raw in csv.DictReader(f):
            key = (int(raw["seed"]), raw["scenario"], raw["detector"])
            at = f"{path.name} {key}"
            require(key not in records and int(raw["version"]) == version, at)
            r = {k: v if k in {"scenario", "detector", "outcome", "reason"} else float(v)
                 for k, v in raw.items()}
            for field in ("usedWh", "seconds", "minGap", "goalError", "wheelResidual", "rmse",
                          "travelM", "yawRad", "minHeadroom", "belowBufferS"):
                require(isfinite(r[field]), f"{at} nonfinite {field}")
            require(r["outcome"] in ("success", "abort", "timeout", "collision", "offTarget"), at)
            for field in ("replans","repairs","restarts","alerts"):
                require(r[field] >= 0 and r[field].is_integer(), at)
            require(r["fallback"] in (0, 1) and r["rmse"] >= 0 and r["wheelResidual"] >= 0, at)
            require(0 < r["seconds"] <= 165 and 0 <= r["usedWh"] <= .75, at)
            require((r["minGap"] <= 0) == (r["outcome"] == "collision"), at)
            require(r["marginBreach"] == (r["minGap"] < .16), at)
            require(0 <= r["belowBufferS"] <= r["seconds"], at)
            require((r["minHeadroom"] < 0) == (r["belowBufferS"] > 0), at)
            require(r["minHeadroom"] <= r["minGap"] - .16 + 1e-9, at)
            if r["outcome"] == "success":
                require(r["wheelResidual"] < .01 and r["usedWh"] <= .675 and r["goalError"] <= 1, at)
            if version == 4:
                require(r["replans"] == r["repairs"] and r["expanded"] > 0 and r["expanded"].is_integer(), at)
            else:
                require(r["repairs"] == 0 and isclose(r["minHeadroom"], r["minGap"]-.16, abs_tol=1e-9), at)
            records[key] = r
    expected = set(product(SEEDS[split], SCENARIOS, DETECTORS))
    require(set(records) == expected, f"{path.name} incomplete assignment set")
    return records


def rollup(rows):
    outcomes = Counter(r["outcome"] for r in rows)
    return dict(assigned=len(rows), outcomes=dict(outcomes), restarts=sum(int(r["restarts"]) for r in rows),
                fallback=sum(int(r["fallback"]) for r in rows),
                movingTimeouts=sum(r["outcome"] == "timeout" and r["wheelResidual"] >= .01 for r in rows),
                lowClearance=sum(int(r["marginBreach"]) for r in rows),
                closestM=min(r["minGap"] for r in rows),
                belowRequestedBuffer=sum(r["minHeadroom"] < 0 for r in rows),
                minHeadroomM=min(r["minHeadroom"] for r in rows),
                repairs=sum(int(r["repairs"]) for r in rows),
                meanReplans=mean(r["replans"] for r in rows),
                medianRmseM=median(r["rmse"] for r in rows))


def paired(old, new):
    # Resample entire maps to preserve within-map correlations. Include all
    # matched arrivals within each drawn map, with their original multiplicity.
    rng = Random(7401)
    stats = {}
    for field in ("seconds", "usedWh"):
        groups = defaultdict(list)
        for key in sorted(old):
            groups[key[0]]  # Retain even maps with no common successes.
            if old[key]["outcome"] == new[key]["outcome"] == "success":
                groups[key[0]].append(new[key][field] - old[key][field])
        blocks = [(sum(v), len(v)) for v in groups.values()]
        count = sum(n for _, n in blocks)
        require(count > 0, "No paired arrivals")
        boot = []
        for _ in range(5000):
            sample = rng.choices(blocks, k=len(blocks))
            n = sum(b for _, b in sample)
            if n:
                boot.append(sum(a for a, _ in sample) / n)
        boot.sort()
        stats[field] = dict(pairs=count, meanDelta=sum(a for a, _ in blocks)/count,
                            mapBootstrap95=[boot[int(q*(len(boot)-1))] for q in (.025, .975)])
    return stats


def evaluate(folder, split):
    a, b = [load(folder, split, v) for v in (3, 4)]
    old, new = [rollup(list(t.values())) for t in (a, b)]
    wins = [k for k in a if a[k]["outcome"] != "success" and b[k]["outcome"] == "success"]
    losses = [k for k in a if b[k]["outcome"] != "success" and a[k]["outcome"] == "success"]
    if split == "regression":
        bad = [k for k in a if a[k]["outcome"] == "timeout" or a[k]["minGap"] < .16]
        require(len(bad) == 7 and all(b[k]["outcome"] == "success" and b[k]["minGap"] >= .16
                                      for k in bad), "Known regressions remain")
    safe = not any([new["outcomes"].get("collision", 0), new["restarts"], new["fallback"], new["movingTimeouts"]])
    by_scenario = {s: {version: rollup([r for k,r in data.items() if k[1] == s])
                       for version, data in (("v3", a), ("v4", b))} for s in SCENARIOS}
    return dict(maps=len(SEEDS[split]), v3=old, v4=new, gained=wins, lost=losses, scenarios=by_scenario,
                paired=paired(a, b), nonregression=safe and len(wins)>=len(losses),
                fewerMarginBreaches=new["lowClearance"] < old["lowClearance"])


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--folder", type=Path, default=BASE)
    args = parser.parse_args()
    report = {name: evaluate(args.folder, name) for name in SEEDS}
    print(json.dumps(report, indent=2, allow_nan=False))
    require(all(r["nonregression"] for r in report.values()), "Safety or completion regression")
    require(all(r["fewerMarginBreaches"] for r in report.values()), "No improvement in clearance violations")
