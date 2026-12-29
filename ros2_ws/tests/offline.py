"""In-process integration of real controller kernels. No middleware timing claims."""
import argparse
import csv
import ctypes as ct
import math
from pathlib import Path
from random import Random
import subprocess
import sys
from tempfile import TemporaryDirectory
import time
import xml.etree.ElementTree as ET

WS = Path(__file__).resolve().parents[1]
ROOT = WS.parent
PKG = WS/'src/selene_ros'
sys.path[:0] = [str(WS), str(PKG), str(ROOT/'tools')]
import robot
from selene_ros import core
from physics5 import Rover, Grid
from lunar import terrain


def validate_model():
    assert robot.build() == robot.DEST.read_text()
    root = ET.parse(robot.DEST).getroot()
    links = {x.get('name') for x in root.findall('link')}
    children = [x.get('link') for x in root.findall('joint/child')]
    assert len(children) == len(links)-1 and set(children) == links-{'base_link'}
    assert all(x.get('link') in links for x in root.findall('joint/parent'))
    assert len(root.findall('joint[@type="continuous"]')) == 6
    assert len(root.findall('joint[@type="revolute"]')) == 8
    assert math.isclose(sum(float(x.get('value')) for x in root.findall('link/inertial/mass')),27.2)
    for t in root.findall('link/inertial/inertia'):
        a,b,c,d = (float(t.get(k)) for k in ['ixx','iyy','izz','ixz'])
        assert min(a,b,c)>0 and a*c>d*d
    for side, sign in [('left',1), ('right',-1)]:
        for axle, x in [('front',.4),('middle',0.),('rear',-.4)]:
            target = side+'_'+axle+'_wheel'
            p = [0.,0.,0.]
            seen = set()
            while target!='base_link':
                assert target not in seen
                seen.add(target)
                joint = root.find(f"joint/child[@link='{target}']/..")
                o = map(float,joint.find('origin').get('xyz').split())
                p = [a+b for a,b in zip(p,o)]
                target = joint.find('parent').get('link')
            assert p == [x,sign*.29,-.20]
    print('URDF consistency passed, 6 wheels, 27.2 kg, 14 movable joints.')


def controller(temp):
    opts = ['c++','-O2','-std=c++17','-Wall','-Wextra','-Werror','-ffp-contract=off',
            '-I'+str(ROOT/'portable'),'-I'+str(PKG/'include')]
    for case in ('guard_test','contracts_test'):
        subprocess.run(opts+[WS/f'tests/{case}.cpp','-o',temp/case],check=True)
        subprocess.run([temp/case],check=True)
    lib = temp/'kernels.so'
    subprocess.run(opts+['-fPIC','-shared',WS/'tests/link.cpp','-o',lib],check=True)
    dll = ct.CDLL(str(lib))
    dll.reset_case.argtypes = []
    dll.reset_case.restype = None
    dll.update.argtypes = [ct.c_int64,ct.POINTER(ct.c_double)]
    dll.update.restype = ct.c_char_p
    return dll


def checks():
    assert not core.plan(3,2,[0,100,0,0,100,0],(0,0),(2,0))
    assert (1,1) in core.plan(3,2,[0,100,0,0,0,0],(0,0),(2,0))
    assert not core.plan(2,2,[0,-1,0,0],(0,0),(1,0))
    assert not core.command_is_valid(900_000_000,650_000_000,.15,.4,.1)
    assert not core.command_is_valid(100,100,.26,.4,.1)
    assert not core.command_is_valid(100,101,.1,.4,.1)
    assert not core.command_is_valid(100,100,.1,.4,float('nan'))
    assert not core.command_is_valid(100,100,.1,-.1,.1)
    assert core.command_is_valid(100,100,.1,.4,.1)
    f = core.Localizer()
    assert f.fix(core.TICK,2.,12.)
    assert not f.fix(core.TICK,190.,12.)
    assert f.update(core.TICK,0.,0.,0.) == (2.,12.,0.,0.)
    assert f.update(7*core.TICK,0.,0.,0.) is None


def exercise(lib, grid, costs, seed, case, trace=None):
    lib.reset_case()
    rng = Random(seed)
    rover = Rover(grid,x=2.,y=12.)
    f = core.Localizer()
    goal = (6,12) if trace is None else (10,15)
    rows = []
    cmd = (0.,0.)
    route = None
    arrival = core.Arrival()
    fault_first = None
    max_speed = 0.
    after_brake = []
    sends = []
    fault_tick = 90
    for k in range(1,2401):
        stamp = k*core.TICK
        state = rover.step(*cmd)
        max_speed = max(max_speed,abs(state['speed']))
        gyro = state['yaw_rate']+rng.gauss(.0005,.003)
        ax = state['ax']+rng.gauss(0,.01)
        rng.gauss(0,.01)
        _,left,_,_,right,_ = [state['omega_'+s]+rng.gauss(0,.012) for s in ('lf','lm','lr','rf','rm','rr')]
        charge = max(0.,min(1.,state['wh']/.75+rng.gauss(0,.0002)))
        beams = list(core.laser(state,costs,grid.nx,grid.ny))
        distance = min(beams)
        done = False
        if k%10==0:
            f.fix(stamp,state['x']+rng.gauss(0,.018),state['y']+rng.gauss(0,.018))
        failed = k >= fault_tick and case!='nominal'
        imu = not (failed and case=='imu_loss')
        m = f.update(stamp,left,right,gyro) if imu else None
        if m is not None:
            if route is None:
                route = core.plan(grid.nx,grid.ny,costs,(round(m[0]),round(m[1])),goal)
                assert route
                if trace is not None:
                    with (trace/"ros-route.csv").open("w",newline="") as out:
                        writer = csv.writer(out,lineterminator="\n")
                        writer.writerow(["x","y"])
                        writer.writerows(route)
            v,w = core.follow(route,m[:3],.42)
            if not route and arrival.update(m,goal):
                assert not failed
                done = True
        else:
            v,w = 0.,0.
        request = m is not None and not (failed and case=='lost_command')
        lag = 7 if failed and case=='delayed' else 0
        if failed and case=='bad_scan':
            distance = float('nan')
        if failed and case=='low_battery':
            charge = .08
        x = (ct.c_double*12)(float(request),lag,v,w,float(imu),.14*left,.14*right,gyro,ax,charge,distance)
        reason = lib.update(stamp,x).decode()
        cmd = (x[2],x[3])
        sends.append(cmd)
        if trace is not None:
            e = m[:3] if m is not None else (None,None,None)
            row = dict(state,sensor_gyro=gyro,sensor_ax=ax,sensor_left=.14*left,
                       sensor_right=.14*right,sensor_charge=charge,
                       est_x=e[0],est_y=e[1],est_yaw=e[2],cmd_v=cmd[0],cmd_w=cmd[1],
                       slip_alert=int(x[11]),guard=reason)
            row.update({f'scan_{i:02d}':v for i,v in enumerate(beams)})
            rows.append(row)
        if done:
            break
        if failed and cmd==(0.,0.) and fault_first is None:
            fault_first = k
            first_reason = reason
        if fault_first is not None:
            assert cmd==(0.,0.), 'Unsafe automatic restart during sustained fault'
            after_brake.append(abs(state['speed']))
            if k >= fault_first+40:
                break
    assert max_speed>.18 and any(v>0 for v,_ in sends[:fault_tick-1])
    if case=='nominal':
        if trace is not None:
            with (trace/'ros-drive.csv').open('w',newline='') as out:
                table = csv.DictWriter(out,fieldnames=list(rows[0]),lineterminator='\n')
                table.writeheader()
                for row in rows:
                    table.writerow({a:f'{b:.9g}' if isinstance(b,float) else b for a,b in row.items()})
        assert done and math.hypot(state['x']-goal[0],state['y']-goal[1]) < .35, (state['x'],state['y'],state['speed'])
        assert abs(state['speed']) < .02
        result = 'estimated_arrival'
    else:
        assert fault_first is not None and fault_first-fault_tick <= 4
        assert after_brake[-1] < .01, (case, after_brake[-1])
        result = first_reason
    return [seed,case,result,k,round(state['x'],6),round(state['y'],6),round(max_speed,6),
            round(abs(state['speed']),6),'' if fault_first is None else (fault_first-fault_tick)*50]


def main():
    args = argparse.ArgumentParser(description=__doc__)
    args.add_argument('--out',type=Path,default=ROOT/'results/v5/ros-offline.csv')
    path = args.parse_args().out
    validate_model()
    checks()
    m=terrain('Site01',13)
    assert not m['missing'].any()
    grid = Grid(m['z'])
    costs = core.exclude(core.terrain_cost(grid),Grid(m['blocked']))
    rows = []
    with TemporaryDirectory() as temp:
        lib = controller(Path(temp))
        path.parent.mkdir(exist_ok=True,parents=True)
        print('Separate turn demonstration',exercise(lib,grid,costs,5100,'nominal',path.parent),flush=True)
        start = time.monotonic()
        for case in ('nominal','lost_command','delayed','imu_loss','bad_scan','low_battery'):
            for seed in range(5100,5105):
                rows.append(exercise(lib,grid,costs,seed,case))
            print(case, rows[-1],flush=True)
        print(f'{len(rows)} offline kernel trials in {time.monotonic()-start:.2f} s. ROS 2 not exercised.')
    path.parent.mkdir(exist_ok=True,parents=True)
    with path.open('w',newline='') as out:
        writer = csv.writer(out,lineterminator='\n')
        writer.writerow('seed case result ticks x_m y_m peak_mps final_mps delay_to_zero_sim_ms'.split())
        writer.writerows(rows)


if __name__=='__main__':
    main()
