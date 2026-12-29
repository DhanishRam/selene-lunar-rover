"""Six-contact, quasi-static suspension experiment. Python 3.10+, standard library.

Coordinate conventions and limitations: documentation/PHYSICS5.md.
Controller inputs are commanded body velocity and yaw rate. The sample dictionary
is simulator truth for sensors and validation, never an autonomy observation.
"""
from __future__ import annotations

import argparse
import csv
import math
from dataclasses import dataclass
from math import atan, cos, hypot, sin, sqrt, tanh
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
NAMES = ("lf", "lm", "lr", "rf", "rm", "rr")
X = (.4, 0., -.4) * 2
Y = (.29,) * 3 + (-.29,) * 3
R, GRAVITY, MASS = .14, 1.62, 27.2
IWHEEL = .5 * .8 * R**2
HALF_TRACK, HALF_BASE = .29, .4
# Derived from the neutral URDF mass properties. See physics5_validate.py.
IZ, CG_Z, CG_X = 2.248721656470588, .2831372549019631, -.0014705882352941168
TORQUE, MAX_OMEGA, MAX_STEER = .95, 8., .75
IDLE, EFFICIENCY, ROLLING = 8., .78, .035


def clamp(value, limit):
    return max(-limit, min(limit, value))


class Grid:
    """Regular 1 m DEM, southern row first. Reject any invalid support request."""
    def __init__(self, data):
        if isinstance(data, (str, Path)):
            with open(data, newline="") as f:
                data = list(csv.reader(f))
        self.z = [list(map(float, row)) for row in data]
        if not self.z or not self.z[0]:
            raise ValueError("Empty DEM")
        self.ny, self.nx = len(self.z), len(self.z[0])
        if self.ny < 2 or self.nx < 2 or any(len(r) != self.nx for r in self.z):
            raise ValueError("Expected a rectangular heightfield of at least 2 x 2")

    def __call__(self, x, y):
        if not (0 <= x <= self.nx - 1 and 0 <= y <= self.ny - 1):
            raise ValueError(f"Wheel outside DEM at {x:.4f}, {y:.4f}")
        i, j = min(int(x), self.nx - 2), min(int(y), self.ny - 2)
        u, v = x - i, y - j
        a, b = self.z[j], self.z[j+1]
        h = (1-v)*((1-u)*a[i]+u*a[i+1]) + v*((1-u)*b[i]+u*b[i+1])
        if not math.isfinite(h):
            raise ValueError("Missing elevation in support footprint")
        return h


def flat(x, y):
    return 0.


def bumps(x, y):
    """Synthetic asymmetric obstacles, with known geometry for testing."""
    return (0.075*math.exp(-((x-1.52)/.29)**2-((y-.29)/.33)**2)
            + .095*math.exp(-((x-2.9)/.45)**2-((y+.29)/.37)**2)
            + .048*math.exp(-((x-4.27)/.35)**2))


def surface(x, y):
    return .13 if 3.5 < x < 4.0 else .64


@dataclass
class Wheel:
    omega: float = 0.
    theta: float = 0.
    steer: float = 0.
    normal: float = 0.
    slip: float = 0.
    torque: float = 0.
    height: float = 0.
    traction: float = 0.


class Rover:
    """Planar velocities on an articulated 3-D support surface.

    step accepts sample-and-hold commands, subdivides them internally, and
    returns an endpoint sample. power is the interval average in watts.
    """
    def __init__(self, terrain=flat, x=0., y=0., yaw=0., mu=.64, wh=.75,
                 h=.0025, rolling=ROLLING, soil=None):
        if not (0 < h <= .005 and math.isfinite(wh) and wh >= 0 and
                math.isfinite(rolling) and rolling >= 0):
            raise ValueError("Bad step size, battery or rolling coefficient")
        self.terrain, self.mu, self.wh, self.h = terrain, mu, wh, h
        self.rolling = rolling
        self.soil = soil  # Optional smooth-wheel shear and compression model.
        self.x, self.y, self.yaw = float(x), float(y), float(yaw)
        self.t = self.speed = self.side = self.yaw_rate = self.power = 0.
        self.ax = self.ay = self.motor_j = self.brake_j = 0.
        self.contact_j = self.rolling_j = self.path = 0.
        self.wheels = [Wheel() for _ in NAMES]
        self.stop = self.parked = False
        self.support()

    def support(self):
        c, s = cos(self.yaw), sin(self.yaw)
        heights = []
        for i, w in enumerate(self.wheels):
            w.height = self.terrain(self.x+c*X[i]-s*Y[i], self.y+s*X[i]+c*Y[i])
            if not math.isfinite(w.height):
                raise ValueError("Nonfinite support height")
            heights.append(w.height)
        f, m, r, F, M, B = heights
        # The rocker pivots .4 m behind the front hub and .2 m ahead of
        # the bogie centre. The differential averages both rocker slopes.
        left, right = atan((f-.5*(m+r))/.6), atan((F-.5*(M+B))/.6)
        self.pitch = (left+right)*.5
        self.roll = atan(((f+m+r)-(F+M+B))/(3*2*HALF_TRACK))
        self.z = .34 + sum(heights)/6
        self.rocker_l, self.rocker_r = left-self.pitch, right-self.pitch
        self.bogie_l, self.bogie_r = atan((m-r)/.4)-left, atan((M-B)/.4)-right
        a, b = math.tan(self.pitch), math.tan(self.roll)
        self.gn = GRAVITY/sqrt(1+a*a+b*b)
        self.gx, self.gy = -a*self.gn, -b*self.gn
        # Quasi-static centre of pressure including lagged load transfer.
        px = CG_X + CG_Z*(self.gx-self.ax)/self.gn
        py = CG_Z*(self.gy-self.ay)/self.gn
        self.margin = min(HALF_BASE-abs(px), HALF_TRACK-abs(py))
        self.stop |= (self.margin <= .035 or self.wh <= 0 or
                      max(abs(self.rocker_l), abs(self.rocker_r),
                          abs(self.bogie_l), abs(self.bogie_r)) >= .55)
        # Axle shares reproduce total load and centre of pressure exactly
        # for supported states. At an extreme only the edge axle carries load.
        shift = clamp(px/HALF_BASE, 1.)
        mid = min(1/3, 1-abs(shift))
        shares = (.5*(1-mid+shift), mid, .5*(1-mid-shift))
        side = clamp(py/HALF_TRACK, 1.)
        for i, w in enumerate(self.wheels):
            w.normal = MASS*self.gn*shares[i % 3]*(.5 + (.5 if i < 3 else -.5)*side)

    def kinetic(self):
        return (.5*MASS*(self.speed**2+self.side**2) + .5*IZ*self.yaw_rate**2 +
                .5*IWHEEL*sum(w.omega**2 for w in self.wheels))

    def park(self, dt):
        # A velocity servo alone creeps on an incline. A spring-applied
        # parking brake dissipates the remaining energy at capture. It may
        # only hold when static traction and wheel torque can balance gravity.
        if (hypot(self.speed, self.side) > .060 or abs(self.yaw_rate) > .10
                or self.margin <= 0 or any(abs(w.omega) > .45 for w in self.wheels)):
            return False
        ca, sa = cos(self.yaw), sin(self.yaw)
        ratio = hypot(self.gx, self.gy)/self.gn
        for x, y, w in zip(X, Y, self.wheels):
            friction = self.mu(self.x+ca*x-sa*y, self.y+sa*x+ca*y) if callable(self.mu) else self.mu
            if self.soil is not None and w.normal > 0:
                friction = min(friction, self.soil.static_limit(w.normal)/w.normal)
            if not (math.isfinite(friction) and friction >= ratio and
                    w.normal*ratio*R <= TORQUE):
                return False
        self.brake_j += self.kinetic()
        self.speed = self.side = self.yaw_rate = self.ax = self.ay = 0.
        self.support()
        for w in self.wheels:
            w.steer += clamp(-w.steer, 1.8*dt)
            w.omega = w.slip = 0.
            w.traction = ratio*w.normal
            w.torque = -w.normal*R*(self.gx*cos(w.steer)+self.gy*sin(w.steer))/self.gn
        return True

    def tick(self, v, omega, dt):
        if self.stop:
            v = omega = 0.
        self.parked = v == 0. and omega == 0. and self.park(dt)
        if self.parked:
            self.wh = max(0., self.wh - dt*IDLE/3600)
            self.stop |= self.wh <= 0
            return
        fx = fy = moment = 0.
        motor = brake = contact = rolling = 0.
        ca, sa = cos(self.yaw), sin(self.yaw)
        for i, w in enumerate(self.wheels):
            x, y = X[i], Y[i]
            tx, ty = v-omega*y, omega*x
            # Minimise steering travel by allowing reverse wheel rotation.
            target = (math.atan2(ty, tx) + math.pi/2) % math.pi - math.pi/2
            w.steer += clamp(clamp(target, MAX_STEER)-w.steer, 1.8*dt)
            c, s = cos(w.steer), sin(w.steer)
            ref = clamp((tx*c+ty*s)/R, MAX_OMEGA)
            w.torque = clamp(.65*(ref-w.omega), TORQUE)
            vx, vy = self.speed-self.yaw_rate*y, self.side+self.yaw_rate*x
            longitudinal, lateral = vx*c+vy*s, -vx*s+vy*c
            slip_v = w.omega*R-longitudinal
            w.slip = slip_v/max(abs(longitudinal), abs(w.omega*R), .10)
            friction = self.mu(self.x+ca*x-sa*y, self.y+sa*x+ca*y) if callable(self.mu) else self.mu
            if not (math.isfinite(friction) and friction >= 0):
                raise ValueError("Invalid contact friction")
            # Tangential force opposes 2-D relative velocity. Its magnitude
            # is bounded by mu*N, even under simultaneous cornering and spin.
            relative = hypot(slip_v, lateral)
            gain = friction*w.normal*tanh(relative/.075)/max(relative, 1e-12)
            compression = 0.
            if self.soil is not None:
                # Only the longitudinal component receives a shear-displacement
                # cap. Preserve a dissipative 2-D direction and the friction cap.
                capacity, compression = self.soil.shear(w.normal, abs(w.slip))
                if abs(slip_v)>1e-12:
                    gain = min(gain, capacity/abs(slip_v))
            drive, corner = gain*slip_v, -gain*lateral
            w.traction = hypot(drive, corner)
            drag = (self.rolling*w.normal + compression)*tanh(longitudinal/.025)
            f = (drive-drag)*c-corner*s
            g = (drive-drag)*s+corner*c
            fx += f
            fy += g
            moment += x*g-y*f
            new = w.omega + dt*(w.torque-R*drive)/IWHEEL
            mean = .5*(w.omega+new)
            motor += max(0., w.torque*mean)
            brake += max(0., -w.torque*mean)
            contact += gain*relative**2
            rolling += drag*longitudinal
            w.theta += dt*mean
            w.omega = new

        ax, ay = fx/MASS+self.gx, fy/MASS+self.gy
        k = 1-math.exp(-dt/.08)
        self.ax += k*(ax-self.ax)
        self.ay += k*(ay-self.ay)
        u, l, r = self.speed, self.side, self.yaw_rate
        self.speed += dt*(ax+r*l)
        self.side += dt*(ay-r*u)
        self.yaw_rate += dt*moment/IZ
        du = dt*.5*(self.speed+u)
        dl = dt*.5*(self.side+l)
        angle = dt*.5*(self.yaw_rate+r)
        cm, sm = cos(self.yaw+.5*angle), sin(self.yaw+.5*angle)
        self.x += cm*du*cos(self.pitch)-sm*dl*cos(self.roll)
        self.y += sm*du*cos(self.pitch)+cm*dl*cos(self.roll)
        self.yaw += angle
        self.path += hypot(du, dl)
        self.motor_j += motor*dt
        self.brake_j += brake*dt
        self.contact_j += contact*dt
        self.rolling_j += rolling*dt
        self.wh = max(0., self.wh - dt*(IDLE + motor/EFFICIENCY)/3600)
        self.support()

    def step(self, v, w, dt=.05):
        if not (math.isfinite(v) and math.isfinite(w) and 0 < dt <= 1.):
            self.stop = True
            raise ValueError("Invalid demand or sample interval. Brake latched.")
        n = max(1, math.ceil(dt/self.h-1e-10))
        previous = self.wh
        for _ in range(n):
            self.tick(v, w, dt/n)
        self.power = 3600*(previous-self.wh)/dt
        self.t += dt
        return self.sample()

    def sample(self):
        state = {key: getattr(self, key) for key in (
            "t", "x", "y", "z", "roll", "pitch", "yaw", "speed", "yaw_rate",
            "wh", "power", "margin", "rocker_l", "rocker_r", "bogie_l", "bogie_r",
            "side", "ax", "ay", "path")}
        state["stop"] = int(self.stop)
        state["parked"] = int(self.parked)
        for field in Wheel.__dataclass_fields__:
            for name, wheel in zip(NAMES, self.wheels):
                state[field+"_"+name] = getattr(wheel, field)
        return state


def write_trace(path, rows):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as f:
        wr = csv.DictWriter(f, list(rows[0]), lineterminator="\n")
        wr.writeheader()
        for row in rows:
            wr.writerow({k: f"{v:.9g}" for k, v in row.items()})


def replay(grid, commands, x=2., y=12., yaw=0.):
    p = Rover(grid, x, y, yaw)
    rows = [p.sample()]
    with open(commands, newline="") as f:
        data = list(csv.DictReader(f))
    if len(data) < 2 or float(data[0]["t"]) != 0:
        raise ValueError("At least two t,v,w rows starting at t=0 required")
    for a, b in zip(data, data[1:]):
        rows.append(p.step(float(a["v"]), float(a["w"]), float(b["t"])-float(a["t"])))
    return rows


def demo():
    p = Rover(bumps, mu=surface)
    rows = [p.sample()]
    for n in range(320):
        v = .52 if n < 272 else 0.
        w = .22 if 196 <= n < 235 else -.16 if 235 <= n < 268 else 0.
        rows.append(p.step(v, w))
    return rows


if __name__ == "__main__":
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--dem", type=Path)
    cli.add_argument("--commands", type=Path)
    cli.add_argument("--out", type=Path, default=ROOT/"results/v5/physics-drive.csv")
    cli.add_argument("--start", nargs=3, type=float, default=(2., 12., 0.), metavar=("X","Y","YAW"))
    a = cli.parse_args()
    if bool(a.dem) != bool(a.commands):
        cli.error("Supply both --dem and --commands, or neither for a synthetic test")
    frames = replay(Grid(a.dem), a.commands, *a.start) if a.dem else demo()
    write_trace(a.out, frames)
    print(f"{len(frames)} states in {a.out}")
