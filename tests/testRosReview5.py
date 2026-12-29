"""Exercise the ROS adapter's message checks and actuator without DDS."""
import csv
import math
from pathlib import Path
import sys
from types import SimpleNamespace as Fields
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'ros2_ws/src/selene_ros'))
from selene_ros.contracts import (Actuator, acquisition_time, motion_reading,
                                  stamp, valid_map, valid_odometry)
from selene_ros.core import Arrival, TICK

START = 40*TICK


def header(t=START, frame='base_link'):
    sec,nanosec = divmod(t,1_000_000_000)
    return Fields(frame_id=frame,stamp=Fields(sec=sec,nanosec=nanosec))


def command(t=START, v=.4, w=.1):
    return Fields(header=header(t),
                  twist=Fields(linear=Fields(x=v,y=0.,z=0.),angular=Fields(x=0.,y=0.,z=w)))


class ActuatorTests(unittest.TestCase):
    def setUp(self):
        self.drive = Actuator()
        self.assertEqual(self.drive.demand(START,0.),(0.,0.))
        self.drive.receive(command(),START,0.)
        self.assertEqual(self.drive.demand(START,0.),(.4,.1))

    def test_duplicate_publishers_cannot_keep_frozen_clock_alive(self):
        for wall in (.05,.15,.25):
            self.drive.receive(command(),START,wall)
            self.assertEqual(self.drive.demand(START,wall),(.4,.1))
        self.assertEqual(self.drive.demand(START,.251),(0.,0.))
        self.drive.receive(command(),START,.30)
        self.assertEqual(self.drive.demand(START,.30),(0.,0.))

    def test_emergency_zero_wins_same_stamp_and_does_not_rearm(self):
        self.drive.receive(command(v=0.,w=0.),START,.01)
        self.drive.receive(command(),START,.02)
        self.assertEqual(self.drive.demand(START,.03),(0.,0.))
        self.drive.receive(command(START+TICK),START+TICK,.05)
        self.assertEqual(self.drive.demand(START+TICK,.05),(.4,.1))

    def test_archived_turn_and_same_stamp_stop_injection(self):
        # Replay only the archived demands. Inject an emergency zero and a
        # replay after every moving sample. The next tick is a fresh command.
        drive = Actuator()
        moving = 0
        with (ROOT/'documentation/evidence/v5/ros-drive.csv').open(newline='') as f:
            rows = list(csv.DictReader(f))
        self.assertEqual(len(rows),821)
        for k,row in enumerate(rows,1):
            now = k*TICK
            wall = float(row['t'])
            self.assertEqual(round(wall*1e9),now)
            expected = float(row['cmd_v']),float(row['cmd_w'])
            msg = command(now,*expected)
            drive.receive(msg,now,wall)
            self.assertEqual(drive.demand(now,wall+.01),expected)
            if expected != (0.,0.):
                moving += 1
                drive.receive(command(now,0.,0.),now,wall+.02)
                drive.receive(msg,now,wall+.03)
                self.assertEqual(drive.demand(now,wall+.04),(0.,0.))
        self.assertGreater(moving,700)

    def test_reordered_command_does_not_replace_brake(self):
        self.drive.receive(command(START+TICK,0.,0.),START+TICK,.05)
        self.drive.receive(command(),START+TICK,.06)
        self.assertEqual(self.drive.demand(START+TICK,.06),(0.,0.))

    def test_bad_packet_revokes_held_demand(self):
        wrong_frame = command()
        wrong_frame.header.frame_id = 'map'
        wrong_axis = command()
        wrong_axis.twist.angular.y = math.nan
        for msg in (command(v=-.1),command(w=.81),command(v=math.nan),wrong_frame,
                    wrong_axis,command(START+TICK),command(-1)):
            drive = Actuator()
            drive.receive(command(),START,0.)
            drive.receive(msg,START,.01)
            self.assertEqual(drive.demand(START,.01),(0.,0.))

    def test_simulation_deadline_and_reversal(self):
        self.assertEqual(self.drive.demand(START+4*TICK,.1),(.4,.1))
        self.assertEqual(self.drive.demand(START+5*TICK,.1),(0.,0.))
        self.assertEqual(self.drive.demand(START,.11),(0.,0.))


class AdapterTests(unittest.TestCase):
    def test_startup_skew_and_outlier(self):
        msg = command()
        self.assertEqual(acquisition_time(msg,0),0)
        self.assertEqual(acquisition_time(msg,START-TICK),START)
        self.assertEqual(acquisition_time(msg,START-TICK-1),0)
        self.assertEqual(acquisition_time(msg,START+4*TICK),START)
        self.assertEqual(acquisition_time(msg,START+4*TICK+1),0)
        msg.header.stamp.nanosec = 1_000_000_000
        self.assertEqual(stamp(msg),0)
        msg.header.stamp = Fields(sec=-1,nanosec=1)
        self.assertEqual(stamp(msg),0)

    def test_replayed_stationary_odometry_cannot_complete_arrival(self):
        arrival = Arrival()
        previous = 0
        samples = [START]*5 + [START+i*TICK for i in range(1,5)]
        for k,t in enumerate(samples):
            accepted = acquisition_time(command(t),t,previous)
            if accepted:
                previous = accepted
                complete = arrival.update((2.,12.,0.,0.),(2,12))
                self.assertEqual(complete,k == len(samples)-1)
        self.assertEqual(arrival.still,5)

    def test_joint_order_and_malformed_arrays(self):
        imu = Fields(header=header(frame='imu_link'),angular_velocity=Fields(z=.3),
                     linear_acceleration=Fields(x=0.))
        joint = Fields(header=header(),name=['right_middle_spin','left_middle_spin'],
                       velocity=[1.,2.],position=[0.,0.])
        self.assertEqual(motion_reading(imu,joint),(2.,1.,.3))
        joint.name += ['left_middle_spin']
        joint.velocity += [2.]
        joint.position += [0.]
        self.assertIsNone(motion_reading(imu,joint))
        joint.name.pop()
        self.assertIsNone(motion_reading(imu,joint))
        joint.velocity.pop()
        joint.position.pop()
        imu.header.frame_id = 'map'
        self.assertIsNone(motion_reading(imu,joint))

    def test_invalid_grid_and_odometry(self):
        pose = Fields(position=Fields(x=-.5,y=-.5,z=0.),
                      orientation=Fields(x=0.,y=0.,z=0.,w=1.))
        grid = Fields(header=header(frame='map'),data=[0,-1,100,23],
                      info=Fields(width=2,height=2,origin=pose,resolution=1.))
        odom = Fields(header=header(frame='map'),child_frame_id='base_link',
                      pose=Fields(pose=pose),twist=Fields(twist=command().twist))
        self.assertTrue(valid_map(grid))
        self.assertTrue(valid_odometry(odom))
        grid.data[-1] = 101
        self.assertFalse(valid_map(grid))
        grid.data[-1] = 0
        odom.child_frame_id = 'imu_link'
        self.assertFalse(valid_odometry(odom))
        odom.child_frame_id = 'base_link'
        pose.orientation.w = 0.
        self.assertFalse(valid_map(grid))
        self.assertFalse(valid_odometry(odom))


if __name__ == '__main__':
    unittest.main()
