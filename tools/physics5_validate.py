"""Independent acceptance checks and drive matrix for the reduced 3-D plant."""
import argparse
import csv
import json
import math
import platform
import sys
import tempfile
import time
import xml.etree.ElementTree as ET
from pathlib import Path

from physics5 import (Rover, Grid, ROOT, X, Y, flat, bumps, write_trace, replay, demo,
                      R, MASS, IZ, CG_X, CG_Z, GRAVITY, ROLLING, IWHEEL, TORQUE,
                      MAX_OMEGA, MAX_STEER, EFFICIENCY, IDLE)

URDF = ROOT/"ros2_ws/src/selene_ros/urdf/selene.urdf"


def check(condition, message):
    if not condition:
        raise AssertionError(message)


def mass_properties():
    """Parallel-axis sum in the level URDF pose, also verifying each hub."""
    robot = ET.parse(URDF).getroot()
    pos = {"base_link": (0., 0., .34)}
    def shifted(p, node):
        origin = node.find("origin")
        check(all(float(v) == 0. for v in origin.get("rpy", "0 0 0").split()), "Neutral rotation")
        return tuple(a+float(b) for a, b in zip(p, origin.get("xyz").split()))
    for joint in robot.findall("joint"):
        child = joint.find("child").get("link")
        pos[child] = shifted(pos[joint.find("parent").get("link")], joint)
        if joint.get("name").endswith("_spin"):
            lim = joint.find("limit")
            check(float(lim.get("effort")) == TORQUE and float(lim.get("velocity")) == MAX_OMEGA,
                  "URDF drive limits differ")
        if joint.get("name").endswith("_steer"):
            lim = joint.find("limit")
            check(float(lim.get("upper")) == MAX_STEER and float(lim.get("velocity")) == 1.8,
                  "URDF steering limits differ")
    mass = mx = my = mz = moment = 0.
    for link in robot.findall("link"):
        inertial = link.find("inertial")
        if inertial is None:
            continue
        x, y, z = shifted(pos[link.get("name")], inertial)
        m = float(inertial.find("mass").get("value"))
        mass += m
        mx += m*x
        my += m*y
        mz += m*z
        moment += m*(x*x+y*y)+float(inertial.find("inertia").get("izz"))
        if link.get("name").endswith("_wheel"):
            check(abs(float(inertial.find("inertia").get("iyy"))-IWHEEL) < 1e-8, "Wheel inertia")
            check(float(link.find("collision/geometry/cylinder").get("radius")) == R, "Radius")
    names = [f"{s}_{a}_wheel" for s in ("left", "right") for a in ("front", "middle", "rear")]
    for x, y, name in zip(X, Y, names):
        check(math.dist((x,y,R),pos[name]) < 1e-8, name)
    values = [mass, mx/mass, my/mass, mz/mass, moment-(mx*mx+my*my)/mass]
    check(math.dist(values, [MASS, CG_X, 0., CG_Z, IZ]) < 1e-8, "URDF aggregate inertia")
    return dict(zip(("massKg", "cgXm", "cgYm", "cgZm", "yawInertiaKgM2"), values))


def exceptions():
    grid = Grid([[0, 1, 2], [2, 3, 4], [4, 5, 6]])
    check(grid(2.,2.) == 6. and grid(.5,.25) == 1., "Boundary/interior bilinear interpolation")
    for callback in (lambda: grid(-.01,0), lambda: Grid([[0,0],[0,math.nan]])(.2,.3),
                     lambda: Grid([[]]), lambda: Rover(h=.01), lambda: Rover(mu=-.2).step(.2,0)):
        try:
            callback()
        except ValueError:
            continue
        raise AssertionError("Invalid input was accepted")
    p = Rover()
    try:
        p.step(math.nan, 0.)
    except ValueError:
        check(p.stop, "Bad command must latch")
    else:
        raise AssertionError("Nonfinite command was accepted")
    p = Rover(wh=.00001)
    p.step(.6,0.)
    check(p.stop and p.wh == 0., "Battery depletion")
    with tempfile.TemporaryDirectory() as work:
        cmd = Path(work)/"commands.csv"
        cmd.write_text("t,v,w\n0,0.5,0\n0.05,0,0\n0.10,0,0\n")
        out = replay(Grid([[0]*37 for _ in range(25)]), cmd)
        check(out[-1]["t"] == .1 and out[1]["x"] > 2., "CSV timing")
    # In static equilibrium the CoP reaches the lateral edge at tan(phi)=b/h.
    for angle in (0, 20, 40, 43, 46, 50):
        slope = math.tan(math.radians(angle))
        p = Rover(lambda x,y: slope*y)
        expected = .29 - CG_Z*slope
        check(abs(p.margin-expected)<1e-9 and p.stop == (expected <= .035), "Rollover threshold")
        check(abs(sum(w.normal for w in p.wheels) - MASS*GRAVITY*math.cos(math.radians(angle)))<1e-8,
              "Static normal load")
    p = Rover(lambda x,y: .2*x, mu=.035)
    p.step(0., 0.)
    check(not p.parked and p.speed < 0., "False parking hold")


def course(x, y):
    return .11*math.exp(-((x-1.35)/.38)**2)


def grade(degrees):
    return lambda x, y: x*math.tan(math.radians(degrees))


# duration in seconds before brake, friction coefficient, step, yaw command.
# Every test also receives 3 s of zero demand. Deliberate hold failures remain.
CASES = {
    "launch": (flat, 1., .64, .0025, 0.),
    "cruise": (flat, 6., .64, .0025, 0.),
    "brake": (flat, 4., .64, .0025, 0.),
    "turn": (flat, 8., .64, .0025, .20),
    "climb": (grade(10), 6., .64, .0025, 0.),
    "descent": (grade(-10), 6., .64, .0025, 0.),
    "loose": (flat, 4., .09, .0025, 0.),
    "asymmetric": (bumps, 10., .64, .0025, 0.),
    "crest": (course, 8., .64, .0025, 0.),
    "low_grip_descent": (grade(-10), 3., .08, .0025, 0.),
    "coarse": (course, 8., .64, .005, 0.),
    "fine": (course, 8., .64, .00125, 0.),
}


def run(case, v):
    terrain, duration, mu, h, yaw = CASES[case]
    p = Rover(terrain, h=h, mu=mu)
    z0, wh0 = p.z, p.wh
    heading = 0.
    pitch = roll = articulation = slip = 0.
    margin = math.inf
    t0 = time.perf_counter()
    hold = []
    for k in range(round(20*(duration+3.))):
        if k == round(20*duration):
            brake_x, speed, omega, path = p.x, p.speed, p.yaw_rate, p.path
        driving = k < round(20*duration)
        s = p.step(v if driving else 0., yaw if driving else 0.)
        if k == 3:
            a = s["speed"]/.2
        if not driving:
            hold.append(s["parked"])
        if k < 10:
            slip += sum(abs(w.slip) for w in p.wheels)/60
        if driving:
            heading = p.yaw
        pitch = max(pitch, abs(p.pitch))
        roll = max(roll, abs(p.roll))
        articulation = max(articulation, abs(p.bogie_l), abs(p.bogie_r))
        margin = min(margin, p.margin)
        check(all(math.isfinite(value) for value in s.values()), "Nonfinite state")
        check(all(w.normal >= -1e-10 and abs(w.torque) <= TORQUE+1e-9 and
                  abs(w.steer) <= MAX_STEER+1e-10 for w in p.wheels), "Wheel limit")
        check(abs(sum(w.normal for w in p.wheels)-MASS*p.gn)<1e-8, "Support resultant")
        # Contact force belongs to the last integration substep. Current normals
        # have already been updated, so test the total bound with slope tolerance.
        check(sum(w.traction for w in p.wheels) <= mu*MASS*GRAVITY+1e-8, "Friction bound")
    wall = time.perf_counter()-t0
    battery = (wh0-p.wh)*3600.
    check(abs(battery-(IDLE*p.t + p.motor_j/EFFICIENCY)) < 1e-6, "Battery integral")
    residual = p.motor_j-p.brake_j-p.contact_j-p.rolling_j-MASS*GRAVITY*(p.z-z0)-p.kinetic()
    check(not p.stop, "Unexpected protective latch")
    if case == "low_grip_descent":
        check(not p.parked and p.speed > .1, "Unphysical hold below static friction threshold")
    elif case != "loose":
        check(p.parked and not p.speed, "Brake capture")
    if case == "launch":
        check(.75 < a <= mu*GRAVITY, "Launch envelope")
    elif case == "cruise":
        check(abs(speed-v)<.02, "Tracking error")
        check(abs(residual)<.01, "Flat work-energy residual")
    elif case == "brake":
        check(p.path-path >= (speed**2-.060**2)/(2*(mu+ROLLING)*GRAVITY)-.005, "Brake distance bound")
    elif case == "turn":
        check(abs(speed/omega-v/yaw)<.10, "Turn radius")
    elif case in ("climb", "descent"):
        check(abs(residual)<.02 and abs(math.degrees(pitch)-10)<1e-6, "Incline work or attitude")
    elif case == "asymmetric":
        check(roll > .035 and articulation>.15, "One-sided articulation")
    elif case == "crest":
        check(p.x > 2. and pitch > .10, "Crest crossing")
    return dict(case=case, demand_mps=v, step_s=h, duration_s=p.t, accel_mps2=a,
                speed_before_mps=speed, yaw_before_rps=omega, heading_rad=heading,
                x_before_m=brake_x, x_m=p.x, path_m=p.path, braking_travel_m=p.path-path,
                end_speed_mps=p.speed, final_park=int(p.parked), traction_loss=int(not p.parked),
                mean_start_abs_slip=slip, peak_pitch_deg=math.degrees(pitch), peak_roll_deg=math.degrees(roll),
                peak_bogie_deg=math.degrees(articulation), min_margin_m=margin,
                used_Wh=battery/3600, work_residual_J=residual, wall_s=wall, realtime_factor=p.t/wall)


def main(out):
    out.mkdir(parents=True, exist_ok=True)
    masses = mass_properties()
    exceptions()
    begin = time.process_time()
    rows = []
    for v in (.4, .5, .6, .7, .8):
        group = {case:run(case,v) for case in CASES}
        check(group["descent"]["braking_travel_m"] > group["brake"]["braking_travel_m"], "Grade braking")
        check(group["climb"]["used_Wh"] > group["cruise"]["used_Wh"], "Grade work")
        check(group["loose"]["mean_start_abs_slip"] > group["launch"]["mean_start_abs_slip"], "Traction response")
        check(abs(group["fine"]["x_before_m"]-group["crest"]["x_before_m"]) < .01, "Step refinement")
        rows.extend(group.values())
    cpu = time.process_time()-begin
    info = dict(model="reduced six-contact simulator", drives=len(rows), staticChecksSeparate=True,
                python=platform.python_version(), platform=platform.system(), architecture=platform.machine(),
                cpuSeconds=cpu, wallSeconds=sum(r["wall_s"] for r in rows), massProperties=masses,
                staticTipDeg=math.degrees(math.atan(.29/CG_Z)),
                parked=sum(r["final_park"] for r in rows))
    if sys.platform in ("darwin","linux"):
        import resource
        info["peakProcessRSSBytes"] = resource.getrusage(resource.RUSAGE_SELF).ru_maxrss * (
            1 if sys.platform == "darwin" else 1024)
    with (out/"physics-runs.csv").open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=rows[0], lineterminator="\n")
        writer.writeheader()
        for r in rows:
            writer.writerow({k:f"{v:.10g}" if isinstance(v,float) else v for k,v in r.items()})
    (out/"physics-summary.json").write_text(json.dumps(info, indent=2)+"\n")
    write_trace(out/"physics-drive.csv", demo())
    print(json.dumps(info, indent=2))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT/"results/v5")
    main(parser.parse_args().out)
