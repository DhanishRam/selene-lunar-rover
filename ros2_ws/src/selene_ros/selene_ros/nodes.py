"""ROS 2 Jazzy adapter for the SELENE companion simulation. All distances in m."""
from pathlib import Path as FilePath
from math import atan2, cos, hypot, isfinite, pi, sin
from random import Random
from time import monotonic

import rclpy
from rclpy.action import ActionServer, GoalResponse, CancelResponse
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.task import Future
from rclpy.time import Time
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import PoseStamped, TransformStamped, TwistStamped
from sensor_msgs.msg import BatteryState, JointState, LaserScan, Imu
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from nav2_msgs.action import NavigateToPose
from rosgraph_msgs.msg import Clock as ClockMsg
from std_msgs.msg import String
from std_srvs.srv import SetBool

from . import core, contracts
from .contracts import stamp
from .physics5 import Grid, Rover

SENSOR = qos_profile_sensor_data
LATCH = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
NS = '/selene/'


def stamped(cls, when, frame):
    msg = cls()
    msg.header.stamp = when
    msg.header.frame_id = frame
    return msg


def joint_readings(state, rng):
    for side in ('left', 'right'):
        for arm in ('rocker', 'bogie'):
            # The plant stores nose-up positive. URDF positive y rotation points down.
            yield side+'_'+arm+'_joint',-state[arm+'_'+side[0]],0.
        for pos in ('front','middle','rear'):
            name = side+'_'+pos
            key = '_'+side[0]+pos[0]
            if pos != 'middle':
                yield name+'_steer',state['steer'+key],0.
            yield name+'_spin',state['theta'+key],state['omega'+key]+rng.gauss(0,.012)


class Simulator(Node):
    """Only this node can read plant state. Sensing is separate from actuation."""
    def __init__(self):
        super().__init__('rover_sim')
        self.rng = Random(self.declare_parameter('seed', 5100).value)
        dem = self.declare_parameter('dem','').value
        self.grid = Grid(dem if dem else [[0.]*37 for _ in range(25)])
        x = self.declare_parameter('start_x',2.).value
        y = self.declare_parameter('start_y',12.).value
        self.costs = core.terrain_cost(self.grid)
        if dem:
            mask_path = FilePath(dem+'.mask')
            mask = Grid(mask_path)
            if (mask.nx,mask.ny)!=(self.grid.nx,self.grid.ny):
                raise ValueError('Survey mask and DEM size must match')
            self.costs = core.exclude(self.costs,mask)
        else:
            # A synthetic barrier forces a detour when driving across the full map.
            for row in range(9,16):
                for col in range(17,20):
                    self.costs[row*37+col] = 100
        if not core.plan(self.grid.nx,self.grid.ny,self.costs,(round(x),round(y)),(round(x),round(y))):
            raise ValueError('Choose an interior, traversable start')
        self.plant = Rover(self.grid,x=x,y=y)
        self.t = 0
        self.actuator = contracts.Actuator()
        self.clock_pub = self.create_publisher(ClockMsg,'/clock',10)
        self.map_pub = self.create_publisher(OccupancyGrid,NS+'terrain_map',LATCH)
        self.imu = self.create_publisher(Imu,NS+'imu',SENSOR)
        self.joint = self.create_publisher(JointState,NS+'joint_states',10)
        self.scan = self.create_publisher(LaserScan,NS+'scan',SENSOR)
        self.battery = self.create_publisher(BatteryState,NS+'battery_state',SENSOR)
        self.fix = self.create_publisher(PoseStamped,NS+'landmark',SENSOR)
        self.create_subscription(TwistStamped,NS+'cmd_vel',self.command,1)
        self.drop_imu = False
        self.paused = False
        self.create_service(SetBool, NS+'pause_simulation', self.pause)
        self.fault = self.declare_parameter('fault','none').value
        self.fault_on = False
        self.create_service(SetBool,NS+'inject_sensor',self.inject)
        self.create_service(SetBool, NS+'drop_imu', self.drop)
        self.create_timer(core.DT,self.step,clock=Clock(clock_type=ClockType.STEADY_TIME))

    def inject(self,request,response):
        response.success = self.fault in ('bad_scan','low_battery','imu_loss')
        self.fault_on = request.data and response.success
        response.message = self.fault
        return response

    def drop(self, request, response):
        self.drop_imu = request.data
        response.success = True
        response.message = 'imu dropout enabled' if self.drop_imu else 'imu restored'
        return response

    def pause(self, request, response):
        # Simulate a stalled time source. Keep DDS and steady watchdogs running.
        self.paused = request.data
        response.success = True
        response.message = 'paused' if self.paused else 'running'
        return response

    def command(self, msg):
        self.actuator.receive(msg,self.t,monotonic())

    def step(self):
        if self.paused:
            return
        v,w = self.actuator.demand(self.t,monotonic())
        state = self.plant.step(v,w)
        self.t += core.TICK
        now = Time(nanoseconds=self.t).to_msg()
        self.clock_pub.publish(ClockMsg(clock=now))
        if self.t == core.TICK:
            m = stamped(OccupancyGrid,now,'map')
            m.info.resolution = 1.
            m.info.width,m.info.height = self.grid.nx,self.grid.ny
            m.info.origin.position.x = m.info.origin.position.y = -.5
            m.info.origin.orientation.w = 1.
            m.data = self.costs
            self.map_pub.publish(m)
        z = stamped(Imu,now,'imu_link')
        z.orientation_covariance[0] = -1.
        z.angular_velocity.z = state['yaw_rate']+self.rng.gauss(.0005,.003)
        z.linear_acceleration.x = state['ax']+self.rng.gauss(0,.01)
        z.linear_acceleration.y = state['ay']+self.rng.gauss(0,.01)
        if not (self.drop_imu or (self.fault_on and self.fault=='imu_loss')):
            self.imu.publish(z)
        j = stamped(JointState,now,'base_link')
        for name,position,velocity in joint_readings(state,self.rng):
            j.name.append(name)
            j.position.append(position)
            j.velocity.append(velocity)
        self.joint.publish(j)
        a = stamped(BatteryState,now,'base_link')
        a.present = True
        a.percentage = max(0.,min(1.,state['wh']/.75+self.rng.gauss(0,.0002)))
        if self.fault_on and self.fault=='low_battery':
            a.percentage = .08
        self.battery.publish(a)
        scan = stamped(LaserScan,now,'lidar_link')
        scan.angle_min,scan.angle_max,scan.angle_increment = -pi/2,pi/2,pi/30
        scan.range_min,scan.range_max,scan.scan_time = .04,4.,core.DT
        scan.ranges = list(core.laser(state,self.costs,self.grid.nx,self.grid.ny))
        if self.fault_on and self.fault=='bad_scan':
            scan.ranges[15] = float('nan')
        self.scan.publish(scan)
        if self.t % (10*core.TICK) == 0:
            p = stamped(PoseStamped,now,'map')
            p.pose.position.x = state['x']+self.rng.gauss(0,.018)
            p.pose.position.y = state['y']+self.rng.gauss(0,.018)
            p.pose.orientation.w = 1.
            self.fix.publish(p)


class Estimator(Node):
    def __init__(self):
        super().__init__('estimator')
        self.filter = core.Localizer()
        self.pairs = {}
        self.odom = self.create_publisher(Odometry,NS+'odom',5)
        self.pose = self.create_publisher(PoseStamped,NS+'estimated_pose',5)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Imu,NS+'imu',self.sensor,SENSOR)
        self.create_subscription(JointState,NS+'joint_states',self.sensor,SENSOR)
        self.create_subscription(PoseStamped,NS+'landmark',self.correct,SENSOR)

    def correct(self,m):
        t = contracts.acquisition_time(m,self.get_clock().now().nanoseconds)
        if m.header.frame_id == 'map' and t:
            self.filter.fix(t,m.pose.position.x,m.pose.position.y)

    def sensor(self,m):
        t = contracts.acquisition_time(m,self.get_clock().now().nanoseconds,self.filter.stamp)
        if not t:
            return
        pair = self.pairs.setdefault(t,{})
        pair[type(m)] = m
        if len(self.pairs)>8:
            del self.pairs[min(self.pairs)]
        if not (Imu in pair and JointState in pair):
            return
        self.pairs.pop(t,None)
        reading = contracts.motion_reading(pair[Imu],pair[JointState])
        if reading is None:
            return
        omega = reading[2]
        pose = self.filter.update(t,*reading)
        if pose is None:
            return
        x,y,yaw,v = pose
        when = m.header.stamp
        p = stamped(PoseStamped,when,'map')
        p.pose.position.x,p.pose.position.y,p.pose.position.z = x,y,.34
        p.pose.orientation.z,p.pose.orientation.w = sin(yaw/2),cos(yaw/2)
        self.pose.publish(p)
        a = stamped(Odometry,when,'map')
        a.child_frame_id = 'base_link'
        a.pose.pose = p.pose
        a.twist.twist.linear.x,a.twist.twist.angular.z = v,omega
        self.odom.publish(a)
        f = stamped(TransformStamped,when,'map')
        f.child_frame_id = 'base_link'
        f.transform.translation.x,f.transform.translation.y,f.transform.translation.z = x,y,.34
        f.transform.rotation = p.pose.orientation
        self.tf.sendTransform(f)


class Mission(Node):
    def __init__(self):
        super().__init__('mission')
        self.grid = self.goal = self.completion = self.goal_handle = None
        self.fault = self.declare_parameter('fault','none').value
        self.fault_on = False
        self.create_service(SetBool,NS+'inject_command',self.inject)
        self.path = []
        self.tracking = False
        self.active = self.finished = False
        self.speed = self.declare_parameter('speed',.42).value
        if not 0 < self.speed <= .7:
            raise ValueError('Require 0 < speed <= .7 m/s')
        self.max_time = self.declare_parameter('timeout_s',150.).value
        self.request = self.create_publisher(TwistStamped,NS+'request',1)
        self.plan_pub = self.create_publisher(Path,NS+'planned_path',LATCH)
        self.status = self.create_publisher(String,NS+'mission_status',LATCH)
        self.create_subscription(OccupancyGrid,NS+'terrain_map',self.map_cb,LATCH)
        self.create_subscription(Odometry,NS+'odom',self.control,5)
        self.server = ActionServer(self, NavigateToPose, NS+'navigate',self.execute,
                                   goal_callback=self.accept,cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.create_timer(.10,self.watchdog,clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.status.publish(String(data='idle'))

    def inject(self,request,response):
        response.success = self.fault in ('delayed','lost_command')
        self.fault_on = request.data and response.success
        response.message = self.fault
        return response

    def map_cb(self,msg):
        if not contracts.valid_map(msg):
            self.grid = None
            if self.goal_handle:
                self.finish('invalid map')
            else:
                self.status.publish(String(data='invalid map'))
            return
        self.grid = msg
        if not self.active:
            self.status.publish(String(data='ready'))
        self.tracking = False
        self.path = []

    def accept(self,goal):
        p = goal.pose.pose.position
        if (self.active or self.grid is None or goal.behavior_tree
                or goal.pose.header.frame_id != 'map'
                or not all(isfinite(v) and v == round(v) for v in (p.x,p.y))):
            return GoalResponse.REJECT
        self.active = True
        return GoalResponse.ACCEPT

    async def execute(self,handle):
        self.completion = Future()
        self.goal_handle = handle
        p = handle.request.pose.pose.position
        self.goal = round(p.x),round(p.y)
        self.path = []
        self.finished = False
        self.tracking = False
        self.arrival = core.Arrival()
        self.last_odom = self.get_clock().now().nanoseconds
        self.start = self.last = monotonic()
        self.status.publish(String(data='planning'))
        reason = await self.completion
        if reason == 'arrived':
            handle.succeed()
        elif reason == 'cancelled':
            handle.canceled()
        else:
            handle.abort()
        result = NavigateToPose.Result()
        result.error_code = 0 if reason == 'arrived' else 1
        result.error_msg = '' if reason == 'arrived' else reason
        self.goal_handle = self.goal = self.completion = None
        self.active = False
        return result

    def finish(self,reason):
        if self.finished or self.goal_handle is None:
            return
        self.finished = True
        self.request.publish(stamped(TwistStamped,self.get_clock().now().to_msg(),'base_link'))
        self.status.publish(String(data=reason))
        self.completion.set_result(reason)

    def watchdog(self):
        if self.goal_handle is None or self.finished:
            return
        if self.goal_handle.is_cancel_requested:
            self.finish('cancelled')
        elif monotonic()-self.last > 2.:
            self.finish('localization lost')
        elif monotonic()-self.start > self.max_time:
            self.finish('timeout')

    def control(self,odom):
        if self.goal_handle is None or self.finished:
            return
        if self.goal_handle.is_cancel_requested:
            self.finish('cancelled')
            return
        # Replayed odometry must not keep the localization watchdog alive
        # or count as additional stationary samples for action completion.
        t = contracts.acquisition_time(odom,self.get_clock().now().nanoseconds,self.last_odom)
        if not t:
            return
        if self.grid is None or not contracts.valid_odometry(odom):
            self.finish('invalid odometry or map')
            return
        self.last_odom = t
        when = odom.header.stamp
        msg = stamped(PoseStamped,when,'map')
        msg.pose = odom.pose.pose
        x,y,q = msg.pose.position.x,msg.pose.position.y,msg.pose.orientation
        self.last = monotonic()
        if not self.tracking:
            m = self.grid
            self.path = core.plan(m.info.width,m.info.height,m.data,(round(x),round(y)),self.goal)
            plan = stamped(Path,when,'map')
            for u,v in self.path:
                p = stamped(PoseStamped,when,'map')
                p.pose.position.x,p.pose.position.y = float(u),float(v)
                p.pose.orientation.w = 1.
                plan.poses.append(p)
            self.plan_pub.publish(plan)
            if not self.path:
                self.finish('no path')
                return
            self.tracking = True
            self.status.publish(String(data='tracking'))
        cmd = stamped(TwistStamped,when,'base_link')
        pose = (x,y,2*atan2(q.z,q.w))
        cmd.twist.linear.x,cmd.twist.angular.z = core.follow(self.path,pose,self.speed)
        if not self.path and self.arrival.update((*pose,odom.twist.twist.linear.x),self.goal):
            self.finish('arrived')
            return
        if self.path:
            self.arrival.still = 0
        if self.fault_on and self.fault=='delayed':
            late = max(0,stamp(cmd)-7*core.TICK)
            cmd.header.stamp = Time(nanoseconds=late).to_msg()
        if not (self.fault_on and self.fault=='lost_command'):
            self.request.publish(cmd)
        f = NavigateToPose.Feedback()
        f.current_pose = msg
        f.distance_remaining = hypot(self.goal[0]-x,self.goal[1]-y)
        self.goal_handle.publish_feedback(f)


def main(name):
    rclpy.init()
    node = {'simulator':Simulator,'estimator':Estimator,'mission':Mission}[name]()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
