"""Message checks shared by the ROS callbacks and the offline adapter tests."""
from math import isfinite
from .core import TICK, command_is_valid


def stamp(msg):
    """Return zero for a malformed or uninitialized ROS simulation stamp."""
    t = msg.header.stamp
    if t.sec < 0 or not 0 <= t.nanosec < 1_000_000_000:
        return 0
    return t.sec * 1_000_000_000 + t.nanosec


def acquisition_time(msg, now, previous=0):
    """Allow one tick of skew between independent /clock and sensor queues."""
    t = stamp(msg)
    if now <= 0 or t <= previous or not -TICK <= now-t <= 4*TICK:
        return 0
    return t


def motion_reading(imu, joint):
    """Read the middle wheel rates in rad/s, regardless of joint ordering."""
    names = joint.name
    left, right = 'left_middle_spin', 'right_middle_spin'
    if (imu.header.frame_id != 'imu_link' or joint.header.frame_id != 'base_link'
            or len(names) != len(joint.position) or len(names) != len(joint.velocity)
            or names.count(left) != 1 or names.count(right) != 1
            or not isfinite(imu.linear_acceleration.x)):
        return None
    samples = (joint.velocity[names.index(left)], joint.velocity[names.index(right)],
               imu.angular_velocity.z)
    return samples if all(map(isfinite, samples)) else None


def valid_map(msg):
    info = msg.info
    pos, q = info.origin.position, info.origin.orientation
    return (msg.header.frame_id == 'map' and info.resolution == 1.
            and (pos.x,pos.y,pos.z) == (-.5,-.5,0.)
            and (q.x,q.y,q.z,q.w) == (0.,0.,0.,1.)
            and info.width > 0 and info.height > 0
            and len(msg.data) == info.width * info.height
            and all(-1 <= value <= 100 for value in msg.data))


def valid_odometry(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    return (msg.header.frame_id == 'map' and msg.child_frame_id == 'base_link'
            and all(map(isfinite,(p.x,p.y,p.z,msg.twist.twist.linear.x)))
            and q.x == 0. and q.y == 0. and abs(q.z*q.z + q.w*q.w - 1.) < 1.e-6)


class Actuator:
    """Sample-and-hold with separate source-time and local receipt deadlines."""
    def __init__(self):
        self.latest = 0
        self.held = None

    def receive(self, msg, now, wall):
        t = stamp(msg)
        v, w = msg.twist.linear, msg.twist.angular
        newer = t > self.latest
        valid = (msg.header.frame_id == 'base_link' and t >= self.latest
                 and v.y == v.z == w.x == w.y == 0.
                 and isfinite(wall) and command_is_valid(now,t,0.,v.x,w.z))
        if t <= now:
            self.latest = max(self.latest,t)
        if not valid:
            self.held = None
        elif newer:
            self.held = (wall,v.x,w.z)
        elif self.held and self.held[1:] != (v.x,w.z):
            # A same-stamp emergency zero overrides motion. A replay cannot
            # then restore motion or extend the original receipt deadline.
            self.held = None

    def demand(self, now, wall):
        if self.held:
            receipt,v,w = self.held
            if command_is_valid(now,self.latest,wall-receipt,v,w):
                return v,w
            self.held = None
        return 0.,0.
