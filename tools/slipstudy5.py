"""Offline wheel-spin study. Protocol and assumptions in documentation/SLIPSTUDY5.md."""
import argparse
import csv
import json
import math
from pathlib import Path
import tempfile

import numpy as np

if __package__:
    from . import nav5, physics5
else:
    import nav5
    import physics5


DT = .05
WINDOW = 10
TICKS = 300
SPLITS = dict(train=range(51000, 51072), validation=range(52000, 52024),
              nominal=range(53000, 53048), shifted=range(54000, 54048))
FOLLOWUP = dict(nominal=range(56000, 56048), shifted=range(57000, 57048))
RULES = ('fused_spin', 'imu_deficit')
FEATURES = ('speed', 'low_speed', 'imu_deficit', 'fused_deficit',
            'fused_spin', 'fused_spin_std', 'wheel_accel', 'body_accel',
            'accel_error', 'turn_rate', 'yaw_error', 'fix_rate', 'fix_age')
METHODS = (*nav5.METHODS, 'logistic')
COUNTS = ('tp', 'fp', 'fn', 'tn')


def labels(slip, rim):
    """Only the scoring/training target sees contact truth."""
    spin = np.maximum(slip, 0.).reshape(-1, WINDOW, 6).mean(axis=(1, 2))
    motion = np.abs(rim).reshape(-1, WINDOW, 6).mean(axis=(1, 2))
    return (spin >= .20) & (motion > .15)


def drive(seed, shifted=False):
    """Independent world and sensor streams. Return observations and truth separately."""
    world, sensor = map(np.random.default_rng, np.random.SeedSequence(seed).spawn(2))
    grade = world.uniform(.08, .17) if shifted else world.uniform(-.06, .09)
    phase = world.uniform(0, 2*math.pi)
    start = world.uniform(.7, 2.2)
    end = start + world.uniform(.7, 2.2)
    weak = world.uniform(.045, .11) if shifted else world.uniform(.09, .24)
    firm = world.uniform(.46, .75)

    def terrain(x, y):
        return grade*x + .016*math.sin(3*x + phase) + .01*math.sin(4*y - phase)

    rover = physics5.Rover(terrain=terrain, mu=lambda x, y: weak if start < x < end else firm)
    commands = list(zip(world.uniform(.22, .83, 10), world.uniform(-.38, .38, 10)))
    scale = 2. if shifted else 1.
    bias = sensor.normal(0, scale*.006)
    noise = sensor.standard_normal((TICKS, 6)).tolist()
    fix_draw = sensor.random(TICKS)
    local = nav5.core.Localizer()
    observations, slip, rim = [], [], []
    for tick, n in enumerate(noise, 1):
        old = rover.speed
        rover.step(*commands[(tick-1)//30], dt=DT)
        spin = [w.omega*physics5.R for w in rover.wheels]
        slip.append([w.slip for w in rover.wheels])
        rim.append(spin)
        # Side-averaged encoders and a gravity-compensated forward IMU.
        left = sum(spin[:3])/3 + scale*.003*n[0]
        right = sum(spin[3:])/3 + scale*.003*n[1]
        gyro = rover.yaw_rate + scale*.004*n[2]
        accel = (rover.speed-old)/DT - rover.yaw_rate*rover.side + bias + scale*.025*n[3]
        ns = tick*nav5.core.TICK
        local.update(ns, left/physics5.R, right/physics5.R, gyro)
        fix, correction = 0, 0.
        if tick == 1 or (tick % 10 == 0 and fix_draw[tick-1] >= (.45 if shifted else .1)):
            x, y = local.x, local.y
            if local.fix(ns, rover.x + scale*.02*n[4], rover.y + scale*.02*n[5]):
                fix = tick
                correction = (local.x-x)*math.cos(local.yaw) + (local.y-y)*math.sin(local.yaw)
        observations.append([left, right, gyro, accel, fix, correction])
    return np.asarray(observations), labels(slip, rim)


def features(observations):
    """Single forward pass. A position residual nudges the integrated speed."""
    data = np.asarray(observations, dtype=float)
    if data.ndim != 2 or data.shape[1] != 6 or not np.isfinite(data).all():
        raise ValueError('Expected finite six-channel measurements')
    rows, window = [], []
    raw = fused = last_rim = drift = rate = 0.
    last_fix = 0
    for tick, (left, right, gyro, accel, fix, correction) in enumerate(data, 1):
        rim = .5*(left + right)
        wheel_accel = (rim-last_rim)/DT
        last_rim = rim
        raw += DT*accel
        fused += DT*accel
        if max(abs(left), abs(right)) < .02:
            raw = fused = 0.
        drift += (fused-rim)*DT
        if fix:
            if fix != tick:
                raise ValueError('Study uses same-tick fixes only')
            if last_fix:
                period = DT*(fix-last_fix)
                rate = correction/period
                # Both terms are displacements since the previous fix.
                fused += .35*max(-.15, min(.15, (correction-drift)/period))
            drift = 0.
            last_fix = fix
        elif correction:
            raise ValueError('Correction without a fix')

        def deficit(speed):
            return max(-1., min(1., 1.-speed/rim)) if abs(rim) > .15 else 0.

        window.append((rim, deficit(raw), deficit(fused), abs(wheel_accel), abs(accel),
                       abs(wheel_accel-accel), abs(gyro), abs((right-left)/.58-gyro)))
        if tick % WINDOW == 0:
            speed, imu, mixed, wheel, body, gap, turn, yaw = np.mean(window, axis=0)
            spin = np.maximum(np.asarray(window)[:, 2], 0.)
            rows.append([speed, float(speed <= .15), imu, mixed, spin.mean(), spin.std(),
                         wheel, body, gap, turn, yaw, rate, min(2., (tick-last_fix)*DT)])
            window.clear()
    return np.asarray(rows).reshape(-1, len(FEATURES))


def portable(fn, observations):
    """The C++ adapter resets its detector on each call and emits every fifth tick."""
    data = np.ascontiguousarray(observations, dtype=np.float64)
    if data.ndim != 2 or data.shape[1] != 6 or not np.isfinite(data).all():
        raise ValueError('Expected finite six-channel measurements')
    out = np.zeros((len(data)//5, 3), dtype=np.uint8)
    if fn(data, len(data), out) != len(out):
        raise ValueError('Portable detector rejected a history')
    return out[1::2].astype(bool)


def sigmoid(z):
    return np.exp(-np.logaddexp(0., -z))


def fit(x, y):
    """Newton updates for summed log loss plus half squared slopes, free intercept."""
    if not y.any() or y.all():
        raise ValueError('Need both classes for training')
    mean = x.mean(axis=0)
    scale = x.std(axis=0)
    scale[scale < 1e-10] = 1.
    design = np.column_stack((np.ones(len(x)), (x-mean)/scale))
    beta = np.zeros(design.shape[1])
    penalty = np.eye(len(beta))
    penalty[0, 0] = 0.
    for _ in range(50):
        p = sigmoid(design @ beta)
        gradient = design.T @ (p-y) + penalty @ beta
        hessian = (design.T*(p*(1-p))) @ design + penalty
        delta = np.linalg.solve(hessian, gradient)
        beta -= delta
        if np.max(np.abs(delta)) < 1e-9:
            return dict(features=list(FEATURES), mean=mean.tolist(), scale=scale.tolist(),
                        intercept=float(beta[0]), weights=beta[1:].tolist())
    raise RuntimeError('Logistic fit did not converge')


def predict(model, x):
    if model['features'] != list(FEATURES):
        raise ValueError('Feature order differs from trained model')
    z = (x-model['mean'])/model['scale']
    return sigmoid(model['intercept'] + z @ model['weights'])


def counts(y, pred):
    return np.bincount((~y).astype(int) + 2*(~pred).astype(int), minlength=4)


def f1(c):
    tp, fp, fn, _ = c.T
    return 2*tp/np.maximum(1, 2*tp+fp+fn)


def scores(c):
    tp, fp, fn, _ = c
    return dict(zip(COUNTS, map(int, c)), precision=float(tp/max(1, tp+fp)),
                recall=float(tp/max(1, tp+fn)), f1=float(f1(c)))


def threshold(y, p):
    _, cut = max((f1(counts(y, p >= i/100)), i/100) for i in range(5, 96))
    return cut


def reliability(y, p):
    bins = []
    group = np.minimum(4, (p*5).astype(int))
    for k in range(5):
        keep = group == k
        bins.append(dict(lower=k/5, n=int(keep.sum()),
                         predicted=float(p[keep].mean()) if keep.any() else None,
                         observed=float(y[keep].mean()) if keep.any() else None))
    return dict(brier=float(np.mean((p-y)**2)), bins=bins)


def paired(c, rng):
    """Replicate whole matched drives. c axes are drive, method, confusion count."""
    draws = rng.integers(len(c), size=(5000, len(c)))
    replicates = c[draws].sum(axis=1)
    delta = f1(replicates[:, -1]) - f1(replicates[:, 0])
    totals = c.sum(axis=0)
    return dict(difference=float(f1(totals[-1])-f1(totals[0])),
                ci95=np.quantile(delta, [.025, .975]).tolist())


def dataset(split, splits=SPLITS):
    for seed in splits[split]:
        observations, y = drive(seed, shifted=split == 'shifted')
        yield seed, observations, features(observations), y


def training_arrays(split):
    _, _, rows, truth = zip(*dataset(split))
    return np.vstack(rows), np.concatenate(truth)


def evaluate(split, model, fn, rng, cutoffs=None):
    """Score the primary study or the follow-up with fresh drives and tuned rules."""
    followup = cutoffs is not None
    splits = FOLLOWUP if followup else SPLITS
    methods = (*RULES, 'logistic') if followup else METHODS
    records, truth, probabilities, by_drive = [], [], [], []
    windows = []
    for seed, observations, x, y in dataset(split, splits):
        p = predict(model, x)
        if followup:
            baselines = np.column_stack([x[:, FEATURES.index(name)] >= cutoffs[name]
                                         for name in RULES])
        else:
            baselines = portable(fn, observations)
            for tick, label, prob in zip(range(WINDOW, TICKS+1, WINDOW), y, p):
                windows.append(dict(seed=seed, end_tick=tick, positive=int(label),
                                    probability=float(prob)))
        decisions = np.column_stack((baselines, p >= model['threshold']))
        matrix = np.array([counts(y, pred) for pred in decisions.T])
        record = dict(split=split, seed=seed)
        for method, values in zip(methods, matrix):
            record.update({method+'_'+field: int(v) for field, v in zip(COUNTS, values)})
        records.append(record)
        by_drive.append(matrix)
        truth.append(y)
        probabilities.append(p)
    c = np.stack(by_drive)
    summary = dict(methods={m: scores(v) for m, v in zip(methods, c.sum(axis=0))})
    if not followup:
        summary['calibration'] = reliability(np.concatenate(truth), np.concatenate(probabilities))
    summary['logistic_minus_'+methods[0]] = paired(c, rng)
    return records, summary, windows


def save_csv(path, records):
    with path.open('w', newline='') as file:
        writer = csv.DictWriter(file, fieldnames=records[0].keys(), lineterminator='\n')
        writer.writeheader()
        writer.writerows(records)


def run(out):
    rng = np.random.default_rng(55000)
    x, y = training_arrays('train')
    model = fit(x, y)
    vx, vy = training_arrays('validation')
    model['threshold'] = threshold(vy, predict(model, vx))
    summary = dict(model=model, train_positive=int(y.sum()), validation_positive=int(vy.sum()),
                   splits={name: [seeds.start, seeds.stop-1] for name, seeds in SPLITS.items()},
                   windows_per_drive=TICKS//WINDOW)
    cuts = {name: threshold(vy, vx[:, FEATURES.index(name)]) for name in RULES}
    check = dict(thresholds=cuts, splits={k: [s.start, s.stop-1] for k, s in FOLLOWUP.items()})
    summary['followup'] = check
    print('Model frozen at threshold', model['threshold'], flush=True)
    records, predictions, checks = [], [], []
    with tempfile.TemporaryDirectory() as temp:
        fn = nav5.detector(temp)
        for split in ('nominal', 'shifted'):
            batch, summary[split], windows = evaluate(split, model, fn, rng)
            predictions.extend(windows)
            records.extend(batch)
            print(split, summary[split]['logistic_minus_fixed'], flush=True)
    rng = np.random.default_rng(58000)
    for split in FOLLOWUP:
        batch, check[split], _ = evaluate(split, model, None, rng, cuts)
        checks.extend(batch)
        print('follow-up', split, check[split]['logistic_minus_fused_spin'], flush=True)
    out.mkdir(parents=True, exist_ok=True)
    (out/'slipstudy.json').write_text(json.dumps(summary, indent=2, allow_nan=False)+'\n')
    save_csv(out/'slipstudy.csv', records)
    save_csv(out/'slipstudy-predictions.csv', predictions)
    save_csv(out/'slipstudy-rules.csv', checks)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out', type=Path, default=nav5.ROOT/'results/v5/slipstudy')
    run(parser.parse_args().out)
