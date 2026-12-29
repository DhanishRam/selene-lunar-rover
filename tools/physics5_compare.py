"""Controlled straight-line model contrast and Site01 development closed loop.

No MATLAB execution is assumed. tests/testPhysics5.m checks the lightweight
reference against the original v4 implementation when MATLAB is available.
"""
import argparse
import csv
import math
from pathlib import Path

from physics5 import ROOT, Rover, Grid, write_trace


def lightweight(v):
    """Specialise rover/roverStep.m to flat 6 N, no slip, identical motors."""
    omega = distance = energy = 0.
    for k in range(180):
        target = v/.14 if k < 120 else 0.
        if k == 120:
            brake_at = distance
        limit = .05*(16 if target < omega else 9)
        omega += max(-limit, min(limit, target-omega))
        speed = .14*omega
        distance += .05*speed
        energy += .05*(8+6*abs(speed))/3600
    return distance, distance-brake_at, energy


def compare(source, out):
    with source.open(newline="") as f:
        data = [r for r in csv.DictReader(f) if r["case"] == "cruise"]
    if len(data) != 5:
        raise ValueError("Expected five cruise traces from physics5_validate.py")
    rows = []
    for row in data:
        demand = float(row["demand_mps"])
        distance, brake, used = lightweight(demand)
        rows.append(dict(speed_mps=demand, light_x_m=distance, physical_x_m=float(row["x_m"]),
                         light_brake_m=brake, physical_brake_m=float(row["braking_travel_m"]),
                         light_Wh=used, physical_Wh=float(row["used_Wh"])))
    write_trace(out/"physics-comparison.csv", rows)


def lunar_loop(out):
    from lunar import terrain
    data = terrain("Site01", 13)
    heights = data["z"].copy()
    heights[data["missing"]] = math.nan
    vehicle = Rover(Grid(heights), x=2., y=12.)
    rows = []
    for k in range(161):
        sample = vehicle.sample()
        t = k*.05
        # Encoders and gyro from the same deterministic sensor fixture as
        # seleneWheelPlant5. The gyro enters feedback during the steering pulse.
        measurement = .14*(round(sample["omega_lm"]*100)+round(sample["omega_rm"]*100))/200
        measurement += .002*math.sin(23*t)
        gyro = sample["yaw_rate"]+.001+.0025*math.sin(17*t+.7)
        v = .4 if k < 120 else 0.
        w = .08 if 55 <= k < 95 else 0.
        demand = v+.25*(v-measurement) if v else 0.
        yaw = w+.25*(w-gyro) if w else 0.
        sample.update(encoder_mps=measurement, gyro_rps=gyro,
                      request_v=v, request_w=w, applied_v=demand, applied_w=yaw)
        rows.append(sample)
        if k < 160:
            vehicle.step(demand,yaw)
    if not vehicle.parked or vehicle.stop or vehicle.x < 3.5:
        raise ArithmeticError("Development drive failed")
    write_trace(out/"physics-site01-tile13.csv",rows)
    print(f"Site01/13 {vehicle.t:.2f} s, {vehicle.path:.4f} m, "
          f"({vehicle.x:.5f}, {vehicle.y:.5f}), {(.75-vehicle.wh):.6f} Wh, parked")


if __name__ == "__main__":
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument("--out", type=Path, default=ROOT/"results/v5")
    a = args.parse_args()
    compare(a.out/"physics-runs.csv",a.out)
    lunar_loop(a.out)
