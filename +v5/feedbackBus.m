function link=feedbackBus(raw,map,drop)
%FEEDBACKBUS Two local nodes and a one-sample actuator hold in Simulink.
% Private bench packet [tick z(9) tilt(2) lidar(31)], no ground-truth fields.
[c,m]=onboardInputs(raw,map);[x,P,w]=initialEstimate(m);
p=v4.start(m,c,P);assert(~isempty(p.route));
hist=[];lastFix=0;stop=false;previous=[0 0];lastStamp=0;
plant=ros2node('/selene_grid_rover',73);control=ros2node('/selene_grid_control',73);
topic='/selene/grid/observations';cmd='/selene/grid/cmd_vel';
tx=ros2publisher(plant,topic,'std_msgs/Float64MultiArray','Depth',1);
rx=ros2subscriber(control,topic,'std_msgs/Float64MultiArray','Depth',1);
cp=ros2publisher(control,cmd,'geometry_msgs/TwistStamped','Depth',1);
sub=ros2subscriber(plant,cmd,'geometry_msgs/TwistStamped','Depth',1);
observations=ros2message(tx);message=ros2message(cp);message.header.frame_id='base_link';
pause(1);
for warm=1:25
    observations.data=[warm;zeros(42,1)];send(tx,observations);wait(rx,warm,false);
    message.header.stamp=stamp(warm);send(cp,message);wait(sub,warm,true);
end
link=struct('exchange',@exchange,'restart',@restart,'plant',plant,'controller',control);
    function restart(settings,survey,loss)
        % A new mission starts after the previous one has consumed its last
        % observation. Sequence numbers restart at 1, distinct from 181.
        [c,m]=onboardInputs(settings,survey);[x,P,w]=initialEstimate(m);
        p=v4.start(m,c,P);assert(~isempty(p.route));
        hist=[];lastFix=0;stop=false;previous=[0 0];lastStamp=0;drop=loss;
    end
    function [motors,report]=exchange(k,z,tilt,beams)
        observations.data=[k z tilt beams]';started=tic;send(tx,observations);
        obs=wait(rx,k,false);
        [demand,pose,mode,accepted]=navigator(k,obs.data(:)');
        message.header.stamp=stamp(k);
        message.twist.linear.x=demand(1);message.twist.angular.z=demand(2);
        received=~(drop && k>=48);frameValid=true;
        if received
            send(cp,message);back=wait(sub,k,true);
            previous=[back.twist.linear.x back.twist.angular.z];lastStamp=k;
            frameValid=strcmp(back.header.frame_id,'base_link');
        end
        elapsedMs=1000*toc(started);
        [previous,stop]=v5.gridGuard(previous,k-lastStamp,received,elapsedMs,frameValid,stop);
        report=struct('pose',pose,'u',previous,'mode',mode,'stopped',stop,'fix',accepted,'ms',elapsedMs);
        v=previous(1);r=previous(2);X=[.4 0 -.4 .4 0 -.4];Y=[.29 .29 .29 -.29 -.29 -.29];
        vx=v-r*Y;vy=r*X;delta=max(-.65,min(.65,mod(atan2(vy,vx)+pi/2,pi)-pi/2));
        omega=(vx.*cos(delta)+vy.*sin(delta))/.14;
        motors=[omega delta([1 3 4 6])]';
    end
    function [demand,pose,mode,accepted]=navigator(k,packet)
        assert(numel(packet)==43 && packet(1)==k);
        z=packet(2:10);tilt=packet(11:12);beams=packet(13:end);
        [x,P,w,accepted,drift,~,hist]=v4.estimate(x,P,w,z,m.landmarks,c,hist,k,k*(z(5)>0));
        if accepted,lastFix=k;end
        pose=x(1:3)';
        if k<=13,demand=[0 0];mode='settle';return;end
        [p,u]=v4.control(p,pose,z,(k-lastFix)*c.dt,accepted,drift,false,[],k*c.dt,c,v4.margin(P,c));
        [u,why]=v5.guidance(u,pose,m,c,tilt,beams);
        if ~isempty(why),p.stopping='abort';p.reason=why;end
        if strcmp(p.reason,'goal stop') || strcmp(p.mode,'arrive'),p.stopping='arrive';end
        if ~isempty(p.stopping) || k>149,u=[0 0];end
        demand=[mean(u)*c.radius diff(u)*c.radius/c.track];mode=p.mode;
    end
end
function s=stamp(k)
s=struct('sec',int32(floor(k/20)),'nanosec',uint32(mod(k,20)*50000000));
end
function packet=wait(sub,k,isCmd)
sw=tic;
while toc(sw)<1.5
    drawnow limitrate
    packet=sub.LatestMessage;
    if ~isempty(packet)
        if isCmd
            t=packet.header.stamp;
            if k==double(t.sec)*20+double(t.nanosec)/5e7,return;end
        elseif packet.data(1)==k
            return
        end
    end
    pause(.001)
end
error('SELENE:gridTimeout','Local grid transport timed out on tick %d.',k);
end
