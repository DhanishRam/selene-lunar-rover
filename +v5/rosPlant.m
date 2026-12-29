function b=rosPlant(map,domain)
%ROSPLANT ROS Toolbox interface for an externally stepped, 20 Hz plant.
% Publish sensor observations only. See documentation/ROS5.md for the bus.
% Disable the Python simulator with simulator:=false before creating this node.
if nargin<2,domain=42;end
assert(exist('ros2node','file')~=0,'SELENE:rosMissing','ROS Toolbox is required.');
node=ros2node('/selene_matlab_plant',domain);
clockPub=ros2publisher(node,'/clock','rosgraph_msgs/Clock');
terrain=ros2publisher(node,'/selene/terrain_map','nav_msgs/OccupancyGrid',...
    'Depth',1,'Durability','transientlocal');
imu=ros2publisher(node,'/selene/imu','sensor_msgs/Imu');
joint=ros2publisher(node,'/selene/joint_states','sensor_msgs/JointState');
battery=ros2publisher(node,'/selene/battery_state','sensor_msgs/BatteryState');
lidar=ros2publisher(node,'/selene/scan','sensor_msgs/LaserScan');
fix=ros2publisher(node,'/selene/landmark','geometry_msgs/PoseStamped');
command=[];last=[];tick=0;
sub=ros2subscriber(node,'/selene/cmd_vel','geometry_msgs/TwistStamped',@receiveCommand,'Depth',1);
msg=ros2message(terrain);
msg.header.frame_id='map';
msg.info.resolution=single(1);
msg.info.height=uint32(size(map.z,1));msg.info.width=uint32(size(map.z,2));
msg.info.origin.position.x=-.5;msg.info.origin.position.y=-.5;msg.info.origin.orientation.w=1;
costs=int8(min(80,round(80*map.slope/tand(15))));
costs(map.blocked)=100;
msg.data=reshape(costs.',[],1);
send(terrain,msg);
b=struct('node',node,'subscriber',sub,'step',@step);

    function receiveCommand(m)
        command=m;last=tic;
    end

    function u=step(z)
        % Output applies to the next interval. The default is a brake demand.
        u=[0 0];tick=tick+1;
        clk=ros2message(clockPub);
        clk.clock.sec=int32(floor(tick/20));
        clk.clock.nanosec=uint32(mod(tick,20)*50000000);
        stamp=clk.clock;
        send(clockPub,clk);
        if ~isempty(z.imu)
            m=ros2message(imu);m.header.stamp=stamp;m.header.frame_id='imu_link';
            m.orientation_covariance(1)=-1;
            m.angular_velocity.z=z.imu(1);
            m.linear_acceleration.x=z.imu(2);m.linear_acceleration.y=z.imu(3);
            send(imu,m);
        end
        m=ros2message(joint);m.header.stamp=stamp;m.header.frame_id='base_link';
        m.name=cellstr(string(z.names(:)));
        m.velocity=double(z.velocity(:));m.position=double(z.position(:));
        assert(numel(m.name)==numel(m.position) && numel(m.position)==numel(m.velocity));
        send(joint,m);
        m=ros2message(battery);m.header.stamp=stamp;m.header.frame_id='base_link';
        m.present=true;m.percentage=single(z.charge);send(battery,m);
        m=ros2message(lidar);m.header.stamp=stamp;m.header.frame_id='lidar_link';
        assert(numel(z.ranges)==31);
        m.angle_min=single(-pi/2);m.angle_max=single(pi/2);m.angle_increment=single(pi/30);
        m.range_min=single(.04);m.range_max=single(4);m.scan_time=single(.05);
        m.ranges=single(z.ranges(:));send(lidar,m);
        if ~isempty(z.fix)
            m=ros2message(fix);m.header.stamp=stamp;m.header.frame_id='map';
            m.pose.position.x=z.fix(1);m.pose.position.y=z.fix(2);
            m.pose.orientation.w=1;send(fix,m);
        end
        if isempty(command) || isempty(last) || toc(last)>.25,return;end
        c=command;
        sent=double(c.header.stamp.sec)+1e-9*double(c.header.stamp.nanosec);
        age=tick/20-sent;
        v=c.twist.linear.x;w=c.twist.angular.z;
        if sent>0 && age>=-1e-8 && age<=.20+1e-8 && strcmp(c.header.frame_id,'base_link')...
                && v>=0 && v<=.7 && abs(w)<=.8
            u=[v w];
        end
    end
end
