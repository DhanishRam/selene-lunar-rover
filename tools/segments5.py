"""Summarize the 50-case Simscape feedback study using its independent traces."""
import argparse
import csv
import math
from pathlib import Path
from statistics import median

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT / "documentation" / "evidence" / "v5"


def read(p):
    with p.open(encoding='utf-8-sig', newline='') as stream:
        return list(csv.DictReader(stream))


def report(source):
    rows = read(source / "grid.csv")
    keys = [(site, tile, seed, loss)
            for site, tile in (("Site01",7),("Site01",13),("Site01",18),("Site01",20),("Site04",23))
            for seed in range(501,506) for loss in range(2)]
    if [(a['site'],int(a['tile']),int(a['seed']),int(a['loss'])) for a in rows] != keys:
        raise ValueError("Require all 50 assignments in the committed order")
    discrepant = []
    for i, row in enumerate(rows, 1):
        frames = read(source / 'segments' / f'run-{i:02d}.csv')
        if [int(r['tick']) for r in frames] != list(range(1,182)):
            raise ValueError(f'Missing sample in case {i}')
        delivered = frames[:47] if int(row['loss']) else frames
        for r in delivered:
            if float(r['latencyMs']) > 250 and not int(r['watchdog']):
                discrepant.append((i,int(r['tick'])))
        row['atLoss'] = float(frames[47]['speed'])
        row['atLatch'] = float(frames[51]['speed'])
        row['after'] = sum(math.dist((float(a['x']),float(a['y'])), (float(b['x']),float(b['y'])))
                           for a,b in zip(frames[51:],frames[52:]))
    nominal = rows[::2]
    loss = rows[1::2]

    def count(panel, key):
        return sum(int(a[key]) for a in panel)

    def values(panel, key):
        return [float(a[key]) for a in panel]

    def mid(panel, key):
        return median(values(panel,key))

    def summary(panel):
        return (f"{count(panel,'passed')}/{len(panel)} | {count(panel,'guardOK')}/{len(panel)} | "
                f"{count(panel,'positionOK')}/{len(panel)} | {count(panel,'motionOK')}/{len(panel)} | "
                f"{mid(panel,'endSpeed')*100:.2f} | {max(values(panel,'tailSpeed'))*100:.2f}")

    print("## Five-slope results\n")
    print("Each of five development windows received five paired sensor seeds. Each run lasted nine simulated seconds. "
          "The summary comes from [50 scored cases](evidence/v5/grid.csv) and [9,050 samples](evidence/v5/segments/). "
          "Recompute it with `python3 tools/segments5.py`. The [independent audit](../tests/testGrid5.py) also checks "
          "energy from the six torque and speed signals.\n")
    print("| Condition | All checks | Guard | Position | Speed | Median end cm/s | Worst final 0.4 s cm/s |")
    print("|---|---:|---:|---:|---:|---:|---:|")
    for label, group in (("Normal",nominal),("Lost",loss)):
        print(f"| {label} | {summary(group)} |")
    print("\nPosition requires an endpoint within 35 cm of the target for nominal runs and x below 2.8 m for command loss. "
          "The motion check requires a peak above 6 cm/s and every speed in the final 0.4 s below 2.5 cm/s. "
          "A speed peak can also come from initial suspension settling.\n")
    print("| Window | Nominal passes | Loss passes | Median nominal error (cm) | Median travel from sample 52 to end after loss (cm) |")
    print("|---|---:|---:|---:|---:|")
    for i in range(0,25,5):
        a,b = nominal[i:i+5], loss[i:i+5]
        name = 'Ridge' if a[0]['site']=='Site01' else 'Shackleton'
        print(f"| {name} {a[0]['tile']} | {count(a,'passed')}/5 | {count(b,'passed')}/5 | "
              f"{100*mid(a,'errorM'):.2f} | {100*mid(b,'after'):.2f} |")
    latched=[r for r in loss if int(r['guardOK'])]
    if latched:
        print(f"\n{sum(s>.06 for s in values(latched,'atLoss'))} of {len(latched)} correctly latched loss cases "
              "were moving faster than 6 cm/s at the first missing command. "
              f"Median speed at the latch was {100*mid(latched,'atLatch'):.2f} cm/s. The subsequent median horizontal travel "
              f"was {100*mid(latched,'after'):.2f} cm, including any sideways drift, reversal or creep. "
              "Travel sums the distances between successive sampled positions.")
    print(f"\nThe simulations took {sum(values(rows,'seconds')):.1f} s in total, excluding setup and export. "
          f"The median ratio of simulated time to wall time was {mid(rows,'rtf'):.2f}. "
          f"The median of the 50 per-drive exchange medians was {mid(rows,'medianMs'):.2f} ms. "
          f"The longest logged exchange with a reply was {max(values(rows,'maxMs')):.2f} ms. "
          f"Logged exchanges above 250 ms with no contemporaneous latch numbered {len(discrepant)}.")
    missed=[r['id'] for r in rows if not int(r['passed'])]
    if missed:
        print("\nCases that missed one or more criteria were " + ", ".join(missed) + ". "
              "The score file identifies the failed checks. These cases stay in the denominator.")


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, default=EVIDENCE)
    report(parser.parse_args().source)
