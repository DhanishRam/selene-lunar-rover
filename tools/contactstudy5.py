"""Replay the 50 level Multibody commands with a planar six-wheel model.

Uses NumPy and the checked-in SLX and CSVs. No MATLAB session is opened.
See documentation/CONTACTSTUDY5.md for the comparison boundary.
"""
from __future__ import annotations

import argparse
import csv
import json
from itertools import product
from pathlib import Path
from zipfile import ZipFile
import xml.etree.ElementTree as ET

import numpy as np

if __package__:
    from .physics5 import (CG_X, CG_Z, GRAVITY, HALF_BASE, HALF_TRACK, IWHEEL, IZ,
                           MASS, R, ROLLING, ROOT, TORQUE, X, Y, Rover)
else:
    from physics5 import (CG_X, CG_Z, GRAVITY, HALF_BASE, HALF_TRACK, IWHEEL, IZ,
                          MASS, R, ROLLING, ROOT, TORQUE, X, Y, Rover)

ARCHIVE = ROOT / 'documentation/evidence/v5'
MODEL = ROOT / 'models/v5/selene5LunarBench.slx'
FIELDS = ('xM', 'yM', 'peakSpeed', 'brakingTravelM', 'positiveWorkJ', 'endSpeed')
ONSET, BRAKE, END = 0.60, 1.40, 3.00
STEERS = (0., .12, -.12, .25, -.25)
TARGETS = (2.5, 1., 1.5, 2., 3., 3.5, 4., 4.5, 5., 5.5)


def disk_settings(model=MODEL):
    """Read the saved parameters, including the friction of all six disks."""
    with ZipFile(model) as archive:
        root = ET.fromstring(archive.read('simulink/systems/system_root.xml'))
    blocks = {b.attrib['Name']: {p.attrib['Name']: p.text for p in b.iter('P')}
              for b in root.findall('Block')}
    values = []
    for side in ('left', 'right'):
        for axle in ('front', 'middle', 'rear'):
            name = f'{side}_{axle}'
            disk = blocks[name + '_disk']
            limit = blocks[name + '_limit']
            contact = blocks[name + '_contact']
            actuator = blocks[name + '_Nm']
            actual = (float(disk['Radius']), disk['RadiusUnits'],
                      float(blocks[name + '_P']['Gain']),
                      float(limit['UpperLimit']), float(limit['LowerLimit']),
                      contact['FrictionType'], contact['FrictionalCriticalVelocityUnits'],
                      actuator['FilteringAndDerivatives'], actuator['SimscapeFilterOrder'])
            if actual != (R, 'm', .65, TORQUE, -TORQUE, 'SmoothStickSlip', 'm/s', 'filter', '1'):
                raise ValueError(f'Unexpected drive settings on {name}')
            values.append((float(contact['CoefficientOfDynamicFriction']),
                           float(contact['CoefficientOfStaticFriction']),
                           float(contact['FrictionalCriticalVelocity']),
                           float(actuator['InputFilterTimeConstant'])))
    dynamic, static, critical, tau = values[0]
    if (len(set(values)) != 1 or not np.isfinite(values).all()
            or not 0 < dynamic <= static or min(critical, tau) <= 0):
        raise ValueError('Check the six saved friction settings')
    return dict(dynamic=dynamic, static=static, critical_mps=critical, actuator_s=tau)


def read_reference(folder):
    """Reject missing, duplicated, reordered or invalid input assignments."""
    ref = np.genfromtxt(folder / 'simscape.csv', names=True, delimiter=',')
    expected = [(i, t, a) for i, (t, a) in enumerate(product(TARGETS, STEERS), 1)]
    actual = list(zip(ref['id'], ref['targetRadSec'], ref['steeringRad']))
    if actual != expected or not np.all(ref['passed'] == 1):
        raise ValueError('Expected the complete settled 10 × 5 command matrix')
    if not all(np.isfinite(ref[k]).all() for k in FIELDS):
        raise ValueError('Nonfinite Multibody metric')
    trace = np.genfromtxt(folder / 'bench-step.csv', names=True, delimiter=',')
    t = trace['t']
    if (not all(np.isfinite(trace[k]).all() for k in trace.dtype.names)
            or t[0] != 0 or abs(t[-1] - END) > 1e-8 or np.any(np.diff(t) < 0)
            or max(np.diff(t)) > .001001):
        raise ValueError('Invalid time history')
    if (abs(trace['x'][-1] - ref['xM'][0]) > 1e-8
            or abs(max(trace['v']) - ref['peakSpeed'][0]) > 1e-8):
        raise ValueError('Trace does not match case 1')
    return ref, trace


def integrate(targets, angles, mu, rolling, dt=.001, scale=.075, actuator=0., keep=(0,)):
    """Vectorised planar dynamics for equal shaft references and opposite steer.

    Each row represents one case. The column order is LF LM LR RF RM RR.
    Rows indexed by keep also return their post-settling histories.
    """
    if not np.isfinite(dt) or dt <= 0:
        raise ValueError('Invalid time step')
    n_drive, n_total = round((BRAKE-ONSET)/dt), round((END-ONSET)/dt)
    if not (0 < dt <= .0025 and abs(n_drive*dt - (BRAKE-ONSET)) < 1e-10
            and abs(n_total*dt - (END-ONSET)) < 1e-10):
        raise ValueError('Use a short time step aligned to the brake command')
    n = len(targets)
    if (not n or np.shape(angles) != (n,) or np.shape(targets) != (n,)
            or not np.isfinite([targets, angles]).all()):
        raise ValueError('Expected two finite command vectors of equal length')
    target = np.asarray(targets)[:, None]
    steer = np.asarray(angles)[:, None] * np.sign(X)
    friction = np.broadcast_to(mu, (n,))[:, None]
    width = np.broadcast_to(scale, (n,))[:, None]
    drag_coefficient = np.broadcast_to(rolling, (n,))[:, None]
    x, y, yaw, u, v, r, ax, ay, peak, braking, work = np.zeros((11, n))
    spin = np.zeros((n, 6))
    # Exact first-order filter for a held torque, including its interval mean.
    duration = np.broadcast_to(actuator, (n,))[:, None]
    if (not np.isfinite([friction, width, drag_coefficient, duration]).all()
            or np.any(width <= 0) or np.any(friction < 0) or np.any(drag_coefficient < 0)
            or np.any(duration < 0)):
        raise ValueError('Invalid contact or filter parameters')
    alpha = -np.expm1(-dt/np.maximum(1e-12, duration))
    weight = duration*alpha/dt
    filtered = np.zeros_like(spin)
    xx, yy = np.array(X), np.array(Y)
    history = np.zeros((len(keep), n_total+1, 2))
    keep = list(keep)
    lag = 1 - np.exp(-dt/.08)
    for k in range(n_total):
        # The flat-ground restriction of Rover.support, with no suspension DOFs.
        sx = (CG_X - CG_Z*ax/GRAVITY) / HALF_BASE
        sy = -CG_Z*ay/GRAVITY / HALF_TRACK
        if np.max(np.abs(sx)) > 2/3 or np.max(np.abs(sy)) >= 1:
            raise ArithmeticError('Load transfer exceeded the modelled support range')
        load = (MASS*GRAVITY * (1/3 + .5*sx[:, None]*np.sign(xx))
                * (.5 + .5*sy[:, None]*np.sign(yy)))
        # Reference stays active after the speed command drops to zero.
        bound = 1.8 * (k+1) * dt
        heading = np.clip(steer, -bound, bound)
        c, s = np.cos(heading), np.sin(heading)
        torque = np.clip(.65*((target if k < n_drive else 0) - spin), -TORQUE, TORQUE)
        vx, vy = u[:, None] - r[:, None]*yy, v[:, None] + r[:, None]*xx
        along, across = vx*c + vy*s, -vx*s + vy*c
        slip = R*spin - along
        relative = np.hypot(slip, across)
        gain = friction*load*np.tanh(relative/width) / np.maximum(1e-12, relative)
        drive, corner = gain*slip, -gain*across
        resist = drag_coefficient*load*np.tanh(along/.025)
        fx = (drive-resist)*c - corner*s
        fy = (drive-resist)*s + corner*c
        applied = torque + weight*(filtered-torque)
        filtered += alpha*(torque-filtered)
        next_spin = spin + dt*(applied - R*drive)/IWHEEL
        work += dt*np.maximum(0, torque*.5*(spin+next_spin)).sum(axis=1)
        spin = next_spin
        a, b = fx.sum(axis=1)/MASS, fy.sum(axis=1)/MASS
        ax += lag*(a-ax)
        ay += lag*(b-ay)
        nu, nv = u + dt*(a+r*v), v + dt*(b-r*u)
        nr = r + dt*(xx*fy - yy*fx).sum(axis=1)/IZ
        du, dv, dpsi = .5*dt*(u+nu), .5*dt*(v+nv), .5*dt*(r+nr)
        mid = yaw + .5*dpsi
        x += np.cos(mid)*du - np.sin(mid)*dv
        y += np.sin(mid)*du + np.cos(mid)*dv
        yaw += dpsi
        if k >= n_drive:
            braking += np.hypot(du, dv)
        u, v, r = nu, nv, nr
        speed = np.hypot(u, v)
        peak = np.maximum(peak, speed)
        history[:, k+1, 0] = x[keep]
        history[:, k+1, 1] = speed[keep]
    metrics = dict(zip(FIELDS, (x, y, peak, braking, work, speed)))
    if not all(np.isfinite(m).all() for m in metrics.values()):
        raise ArithmeticError('Nonfinite model output')
    return metrics, history


def errors(delta):
    return {'bias': float(np.mean(delta)), 'mae': float(np.mean(np.abs(delta))),
            'rmse': float(np.mean(delta**2)**.5), 'max_abs': float(max(abs(delta)))}


def impulse_check(trace, lag):
    """Reconstruct straight-line speed by cancelling tire force in two balances.

    Integrate piecewise-linear commands on their variable time grid. A first
    order actuator removes lag * (filtered_final - filtered_initial) from
    command impulse. Assume the rover and actuator are at rest at onset.
    """
    window = trace[trace['t'] >= ONSET]
    t = window['t']
    h = np.diff(t)
    tau, spin = (sum(window[f'{name}_{wheel}'] for wheel in range(1, 7))
                 for name in ('tau', 'omega'))
    impulse = np.r_[0., np.cumsum(.5*h*(tau[1:] + tau[:-1]))]
    filtered = np.zeros_like(tau)
    for k, dt in enumerate(h):
        if dt == 0:
            filtered[k+1] = filtered[k]
            continue
        alpha = -np.expm1(-dt/lag)
        filtered[k+1] = (filtered[k] + alpha*(tau[k]-filtered[k])
                         + (tau[k+1]-tau[k])*(1-alpha*lag/dt))
    translation = impulse - IWHEEL*(spin-spin[0])
    # The recorded speed is unsigned. Report uniformly time-weighted residuals.
    grid = np.linspace(ONSET, END, 2401)
    def residual(momentum):
        return errors(np.interp(grid, t, abs(momentum)/(MASS*R) - window['v']))
    return {'unfiltered_mps': residual(translation),
            'filtered_mps': residual(translation - lag*filtered)}


def study(folder=ARCHIVE):
    settings = disk_settings()
    ref, trace = read_reference(folder)
    profiles = {'nominal': (Rover().mu, ROLLING, .075, 0.),
                'friction_only': (settings['dynamic'], ROLLING, .075, 0.),
                'disk_sliding': (settings['dynamic'], 0., .075, 0.),
                'disk_velocity': (settings['dynamic'], 0., settings['critical_mps'], 0.),
                'disk_filter': (settings['dynamic'], 0., settings['critical_mps'],
                                settings['actuator_s'])}
    mu, rolling, scale, actuator = np.repeat(list(profiles.values()), len(ref), axis=0).T
    cases = (np.tile(ref['targetRadSec'], len(profiles)),
             np.tile(ref['steeringRad'], len(profiles)), mu, rolling)
    indices = [i*len(ref) for i in range(len(profiles))]
    coarse, _ = integrate(*cases, dt=.0002, scale=scale, actuator=actuator, keep=())
    fine, histories = integrate(*cases, dt=.0001, scale=scale, actuator=actuator, keep=indices)
    rows, summary = [], {'disk': settings, 'cases': len(ref),
                         'case1_impulse': impulse_check(trace, settings['actuator_s']),
                         'profiles': {}}
    for index, (label, (friction, drag, smoothing, lag)) in enumerate(profiles.items()):
        block = slice(index*len(ref), (index+1)*len(ref))
        details = {'mu': friction, 'rolling': drag, 'smoothing_mps': smoothing, 'actuator_s': lag,
                   'errors': {}, 'max_step_change': {}}
        for field in FIELDS:
            delta = fine[field][block] - ref[field]
            details['errors'][field] = errors(delta)
            details['max_step_change'][field] = float(
                max(abs(fine[field][block] - coarse[field][block])))
        # Time series agreement is available only for the first straight run.
        history = histories[index]
        t = np.linspace(ONSET, END, len(history))
        for col, key in enumerate(('x', 'v')):
            sampled = np.interp(t, trace['t'], trace[key])
            if key == 'x':
                sampled -= sampled[0]
            details['case1_' + key] = errors(history[:, col] - sampled)
        summary['profiles'][label] = details
        for j, case in enumerate(ref):
            row = {'profile': label, 'id': int(case['id']), 'targetRadSec': case['targetRadSec'],
                   'steeringRad': case['steeringRad']}
            for field in FIELDS:
                row['bench_' + field] = case[field]
                row['planar_' + field] = fine[field][block][j]
                row['error_' + field] = row['planar_' + field] - case[field]
            rows.append(row)
    return rows, summary


def write_results(out, rows, summary):
    out.mkdir(exist_ok=True, parents=True)
    with (out / 'contactstudy.csv').open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0], lineterminator='\n')
        writer.writeheader()
        for row in rows:
            writer.writerow({k: format(v, '.12g') if isinstance(v, float) else v
                             for k, v in row.items()})
    (out / 'contactstudy.json').write_text(
        json.dumps(summary, indent=2, allow_nan=False) + '\n', encoding='utf-8')


def plot_results(out, rows):
    """Optional figure. Group mirrored commands only in the right panel."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt

    ink, muted, teal, orange = '#112c40', '#476478', '#00817d', '#bf591b'
    speeds = sorted(TARGETS)
    by_command = {(a['profile'], a['targetRadSec'], a['steeringRad']): a for a in rows}
    fig, (left, right) = plt.subplots(1, 2, figsize=(12, 4.9))
    fig.subplots_adjust(left=.068, right=.978, bottom=.22, top=.71, wspace=.26)
    fig.text(.068, .91, 'How closely does the planar model reproduce the bench?',
             fontsize=19, color=ink, weight='bold')
    fig.text(.068, .84, 'Six wheels on a level plane   /   0.8 s drive pulse   /   1.6 s of braking',
             fontsize=11, color=muted)
    for ax, title in zip((left, right), ('Forward travel, straight runs (mm)',
                                         'Braking error, disk settings (mm)')):
        ax.set_title(title, loc='left', color=ink, weight='bold', fontsize=12, pad=12)
        ax.spines[:].set_visible(False)
        ax.grid(axis='y', color='#dce6ec')
        ax.set_axisbelow(True)
        ax.tick_params(length=0, colors=muted, pad=5)
        ax.set_xticks(speeds)
        ax.set_xlabel('Shaft request (rad/s)', color=muted, labelpad=7)
    for profile, key, name, style, color in (
            ('nominal', 'planar_xM', 'Nominal', '--', orange),
            ('disk_filter', 'planar_xM', 'Disk settings', '-', teal),
            ('disk_filter', 'bench_xM', 'Multibody', 'o', ink)):
        travel = [1e3*by_command[profile, speed, 0.][key] for speed in speeds]
        left.plot(speeds, travel, style, label=name, lw=2.3, color=color,
                  markersize=7, markerfacecolor='none', markeredgewidth=1.5)
    left.set_ylim(0, 560)
    right.axhline(0., color=ink, lw=1)
    for angle, marker, color in ((0., 'o', ink), (.12, '^', teal), (.25, 's', orange)):
        delta = [1e3*np.mean([by_command['disk_filter', speed, a]['error_brakingTravelM']
                              for a in STEERS if abs(a) == angle]) for speed in speeds]
        right.plot(speeds, delta, marker, color=color, ms=6,
                   label=f'±{angle} rad' if angle else 'Straight')
    right.set_ylim(-1.5, 2.75)
    right.set_yticks(range(-1, 3))
    for ax in (left, right):
        ax.legend(frameon=False, loc='upper center', bbox_to_anchor=(.5, -.25),
                  labelcolor=ink, ncol=3, columnspacing=1.4, handletextpad=.5)
    fig.savefig(out/'contactstudy.png', dpi=160, facecolor='white')
    plt.close(fig)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--reference', type=Path, default=ARCHIVE)
    parser.add_argument('--out', type=Path, default=ROOT / 'results/v5')
    parser.add_argument('--plot', action='store_true', help='Render the chart with Matplotlib')
    args = parser.parse_args()
    data, report = study(args.reference)
    write_results(args.out, data, report)
    if args.plot:
        plot_results(args.out, data)
    for name, result in report['profiles'].items():
        print(name, 'MAE', {key: round(value['mae'], 6)
                            for key, value in result['errors'].items()})
