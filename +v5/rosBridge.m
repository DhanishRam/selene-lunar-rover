function b=rosBridge(domain)
%ROSBRIDGE Connect a MATLAB monitor to the companion simulation.
% b=v5.rosBridge(42); pause(2); disp(b.read()); b.stop();
% Read the latest values asynchronously. A motion command is never published.
if nargin<1,domain=42;end
assert(exist('ros2node','file')~=0,'SELENE:rosMissing','ROS Toolbox is required.');
node=ros2node('/selene_monitor',domain);
pose=ros2subscriber(node,'/selene/estimated_pose','geometry_msgs/PoseStamped','Depth',1);
imu=ros2subscriber(node,'/selene/imu','sensor_msgs/Imu','Depth',1,'Reliability','besteffort');
scan=ros2subscriber(node,'/selene/scan','sensor_msgs/LaserScan','Depth',1,'Reliability','besteffort');
battery=ros2subscriber(node,'/selene/battery_state','sensor_msgs/BatteryState',...
    'Depth',1,'Reliability','besteffort');
guard=ros2subscriber(node,'/selene/safety_status','std_msgs/String','Depth',1);
status=ros2subscriber(node,'/selene/mission_status','std_msgs/String','Depth',1,...
    'Durability','transientlocal');
slip=ros2subscriber(node,'/selene/slip_status','std_msgs/Bool','Depth',1);
health=ros2subscriber(node,'/diagnostics','diagnostic_msgs/DiagnosticArray',@heartbeat,'Depth',1);
estop=ros2svcclient(node,'/selene/estop','std_srvs/SetBool');
last=[];diagnostic=[];
b=struct('node',node,'health',health,'read',@readState,'stop',@stop);

    function heartbeat(msg)
        % Require the supervisor by name. Another node can use /diagnostics.
        for i=1:numel(msg.status)
            if strcmp(msg.status(i).name,'selene/supervisor')
                last=tic;diagnostic=msg.status(i);
                break;
            end
        end
    end

    function out=readState()
        age=Inf;
        if ~isempty(last),age=toc(last);end
        out=struct('supervisorAlive',age<.5,'ageSeconds',age,...
            'diagnostic',diagnostic,'pose',pose.LatestMessage,'imu',imu.LatestMessage,...
            'scan',scan.LatestMessage,'battery',battery.LatestMessage,...
            'guard',guard.LatestMessage,'mission',status.LatestMessage,'slip',slip.LatestMessage);
    end

    function ok=stop()
        request=ros2message(estop);
        request.data=true;
        [response,received]=call(estop,request,'Timeout',1);
        ok=received && response.success;
        assert(ok,'SELENE:rosEstop','No positive emergency stop acknowledgement.');
    end
end
