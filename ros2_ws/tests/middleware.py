"""Live Jazzy acceptance test. Run once per fresh launch via campaign.sh."""
import argparse
import json
from pathlib import Path
from time import monotonic
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String
from std_srvs.srv import SetBool
from selene_ros.contracts import stamp, valid_odometry


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument('case')
    cli.add_argument('seed',type=int)
    cli.add_argument('output',type=Path)
    args = cli.parse_args()
    rclpy.init()
    node = Node('observe_jazzy')
    calls, velocities, statuses, positions, missions = [],[],[],[],[]
    requests, command_times = [], []
    latch = QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL)
    def request(m):
        requests.append((monotonic(),m.twist.linear.x,m.twist.angular.z))
    def command(m):
        assert m.header.frame_id == 'base_link'
        command_times.append(stamp(m))
        velocities.append((monotonic(), m.twist.linear.x, m.twist.angular.z))
    def status(m):
        statuses.append((monotonic(),m.data))
    def position(m):
        assert valid_odometry(m) and stamp(m)>0
        positions.append((m.pose.pose.position.x,m.pose.pose.position.y,m.twist.twist.linear.x))
    def mission(m):
        missions.append(m.data)
    node.create_subscription(TwistStamped,'/selene/cmd_vel',command,10)
    node.create_subscription(TwistStamped,'/selene/request',request,10)
    node.create_subscription(String,'/selene/safety_status',status,10)
    node.create_subscription(Odometry,'/selene/odom',position,10)
    node.create_subscription(String,'/selene/mission_status',mission,latch)

    def wait(condition,timeout,why):
        limit = monotonic()+timeout
        while not condition():
            if monotonic()>limit:
                raise RuntimeError(f'Timeout {why}. Last messages {statuses[-3:]} {missions[-3:]}')
            rclpy.spin_once(node,timeout_sec=.05)

    def invoke(service, value=True):
        client = node.create_client(SetBool,'/selene/'+service)
        assert client.wait_for_service(timeout_sec=5.)
        t0 = monotonic()
        future = client.call_async(SetBool.Request(data=value))
        wait(future.done,5.,service)
        assert future.result().success
        calls.append(1000*(monotonic()-t0))
        return t0

    def navigate(x):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = 12.
        goal.pose.pose.orientation.w = 1.
        pending = client.send_goal_async(goal)
        wait(pending.done,6.,'goal response')
        handle = pending.result()
        assert handle.accepted, 'Goal rejected. Verify terrain map delivery.'
        return handle,handle.get_result_async()

    def probe_stop_and_clock():
        # After the nominal drive, request the return leg while latched. The
        # planner should ask for a turn, and the actuator must see only zero.
        start = len(velocities)
        n = len(requests)
        handle,result = navigate(2.)
        wait(lambda:sum(abs(w)>.15 for _,_,w in requests[n:])>=6 and
             len(velocities)>=start+5,5.,'requests against latched stop')
        assert all(v==w==0. for _,v,w in velocities[start:])
        stopped_samples = len(velocities)-start
        released = invoke('estop',False)
        wait(lambda:any(t>=released and abs(w)>.15 for t,_,w in velocities),
             4.,'turn after fresh request')
        invoke('pause_simulation')
        frozen = monotonic()
        wait(lambda:monotonic()-frozen>=1.,2.,'frozen clock watchdog')
        observed = [i for i,(t,_,_) in enumerate(velocities) if t>=frozen+.50]
        assert len(observed)>=5
        assert len({command_times[i] for i in observed})==1
        assert all(velocities[i][1:]==(0.,0.) for i in observed)
        # A steady watchdog must also allow action cancellation without /clock.
        cancel = handle.cancel_goal_async()
        wait(cancel.done,3.,'cancel paused action')
        wait(result.done,3.,'paused action termination')
        assert result.result().status == GoalStatus.STATUS_CANCELED
        invoke('estop')
        invoke('pause_simulation',False)
        wait(lambda:statuses[-1][1]=='estop' and command_times[-1]>command_times[observed[-1]],
             3.,'stopped after resuming clock')
        assert velocities[-1][1:]==(0.,0.)
        return {'latched_zero_samples':stopped_samples,'frozen_zero_samples':len(observed),
                'paused_action_cancelled':True}

    try:
        client = ActionClient(node,NavigateToPose,'/selene/navigate')
        assert client.wait_for_server(timeout_sec=20.)
        wait(lambda:missions and missions[-1]=='ready' and len(positions)>10
             and statuses and len(velocities)>=5,15.,'valid map and telemetry')
        assert all(v==w==0. for _,v,w in velocities), 'Motion before first action'
        startup_samples = len(velocities)
        handle,result = navigate(6.)
        wait(lambda: any(v>.15 for _,v,_ in velocities) and positions[-1][0]>2.40,
             18.,'closed-loop motion')
        observed_ms = None
        if args.case == 'nominal':
            wait(result.done,32.,'arrival')
            assert result.result().status==GoalStatus.STATUS_SUCCEEDED
            assert abs(positions[-1][0]-6.) < .4 and abs(positions[-1][2]) < .03
        else:
            service = ('inject_command' if args.case in ('lost_command','delayed')
                       else 'inject_sensor')
            t0 = invoke(service)
            expected = {'lost_command':{'command'}, 'imu_loss':{'command','motion'},
                        'delayed':{'command'}, 'bad_scan':{'scan'},'low_battery':{'reserve'}}
            wait(lambda:any(t>=t0 and s in expected[args.case] for t,s in statuses),1.5,'guard state')
            wait(lambda:monotonic()-t0>=1.5,3.,'sustained zero')
            samples = [(t,v,w) for t,v,w in velocities if t>=t0+.60]
            assert len(samples)>=8 and all(v==0. and w==0. for _,v,w in samples), samples
            observed_ms = round(1000*(next(t for t,v,w in velocities if t>=t0 and v==0. and w==0.)-t0),2)
            if not result.done():
                cancel = handle.cancel_goal_async()
                wait(cancel.done,5.,'cancel')
            wait(result.done,5.,'action termination')
            assert result.result().status in (GoalStatus.STATUS_ABORTED,GoalStatus.STATUS_CANCELED)
        end = positions[-1]
        locked = invoke('estop')
        wait(lambda:statuses[-1][1]=='estop' and velocities[-1][0]>=locked
             and velocities[-1][1:]==(0.,0.),3.,'estop latch')
        probe = probe_stop_and_clock() if args.case=='nominal' and args.seed==5100 else None
        out = {'case':args.case, 'seed':args.seed,'passed':True,
               'service_round_trip_wall_ms':calls,'first_zero_receipt_wall_ms':observed_ms,
               'estimated_end_xyv':end,'observed_commands':len(velocities),
               'startup_zero_samples':startup_samples,'stop_and_clock_probe':probe}
        print(json.dumps(out))
        args.output.write_text(json.dumps(out,indent=2)+'\n')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__=='__main__':
    main()
