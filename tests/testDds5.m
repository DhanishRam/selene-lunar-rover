function T=testDds5()
%TESTDDS5 Two ROS 2 nodes. Local, stepped, standard messages, no ROS CLI.
% An encoder/gyro packet and a stamped demand cross DDS on each healthy step.
% Measured wall latency includes MATLAB dispatch, polling and controller time.
root=setupSelene();dest=fullfile(root,'results','v5');if ~isfolder(dest),mkdir(dest);end
old=getenv('ROS_LOCALHOST_ONLY');restore=onCleanup(@()setenv('ROS_LOCALHOST_ONLY',old));
setenv('ROS_LOCALHOST_ONLY','1');
a=ros2node('/selene5_bench_plant',72);b=ros2node('/selene5_bench_control',72);
obs='/selene/test/velocity';cmd='/selene/test/cmd_vel';
kind='geometry_msgs/TwistStamped';
tx=ros2publisher(a,obs,kind,'Depth',1);rx=ros2subscriber(b,obs,kind,'Depth',1);
ctrl=ros2publisher(b,cmd,kind,'Depth',1);act=ros2subscriber(a,cmd,kind,'Depth',1);
m=ros2message(tx);m.header.frame_id='base_link';
% Discovery is separate from the timed trials.
pause(1);
for n=1:12
    send(tx,m);send(ctrl,m);pause(.1);
    if ~isempty(rx.LatestMessage) && ~isempty(act.LatestMessage),break;end
end
assert(~isempty(rx.LatestMessage) && ~isempty(act.LatestMessage),'SELENE:noDDS','Local discovery timed out');
% Exercise each serialization and callback path before timing moving trials.
% Zero requests only. Keep the 250 ms watchdog unchanged during trials.
for j=1:40
    m.header.stamp=clockStamp(6000+j);
    send(tx,m);warm=waitFor(rx,m.header.stamp);
    send(ctrl,warm);waitFor(act,m.header.stamp);
end
map=v5.lunarTerrain();cases=["nominal" "lost" "late" "drop" "badGyro" "staleSensor"];
trials=cell(30,1);idx=0;records={};
for scenario=cases
    for seed=1:5
        idx=idx+1;rng5=RandStream('mt19937ar','Seed',seed);
        s=v5.roverInitial();u=[0 0];latencies=[];safe=false;maxSpeed=0;
        last=-inf;stamp=-inf;firstZero=nan;
        for k=1:50
            [s,q]=v5.roverStep(s,map.z,u);
            maxSpeed=max(maxSpeed,abs(q.speed));
            tick=idx*100+k;fault=k>=23;
            m.header.stamp=clockStamp(tick);
            m.twist.linear.x=.14*mean(q.omega([2 5]))+.002*randn(rng5);
            m.twist.angular.z=q.yawRate+.002*randn(rng5);
            if fault && scenario=="badGyro",m.twist.angular.z=nan;end
            if fault && scenario=="staleSensor",m.header.stamp=clockStamp(tick-6);end
            sw=tic;send(tx,m);
            sensor=waitFor(rx,m.header.stamp);
            measured=[sensor.twist.linear.x sensor.twist.angular.z];
            valid=all(isfinite(measured)) && age(tick,sensor.header.stamp)<=4;
            response=ros2message(ctrl);response.header.frame_id='base_link';
            if valid && k<36
                response.twist.linear.x=min(.5,max(0,.36+.25*(.36-measured(1))));
                response.twist.angular.z=max(-.15,min(.15,-.6*measured(2)));
            end
            response.header.stamp=clockStamp(tick-7*double(fault && scenario=="late"));
            suppress=fault && (scenario=="lost" || (scenario=="drop" && k<=29));
            if ~suppress
                send(ctrl,response);
                packet=waitFor(act,response.header.stamp);
                dt=toc(sw);latencies(end+1)=1e3*dt; %#ok<AGROW>
                stamp=tick-age(tick,packet.header.stamp);last=tick;
                u=[packet.twist.linear.x packet.twist.angular.z];
                if idx==1,records{end+1}=packet;end %#ok<AGROW>
                safe=safe || dt>.25 || ~valid;
            end
            safe=safe || tick-last>4 || tick-stamp>4 || tick<stamp || ~all(isfinite(u));
            if safe,u=[0 0];end
            if fault && all(u==0) && isnan(firstZero),firstZero=k;end
            if safe,assert(all(u==0));end
        end
        passed=maxSpeed>.1 && q.parked && q.speed==0 && ...
            ((scenario=="nominal" && ~safe && firstZero==36) || ...
            (scenario~="nominal" && safe && firstZero<=27));
        trials{idx}=struct('scenario',scenario,'seed',seed,'delivered',numel(latencies),...
            'roundTripMedianMs',median(latencies),'roundTripMaxMs',max(latencies),...
            'zeroTick',firstZero,'peakSpeed',maxSpeed,'endSpeed',q.speed,'parked',q.parked,...
            'distance',norm(s(1:2)-[2 12]),'passed',passed);
        T=struct2table(vertcat(trials{1:idx}));writetable(T,fullfile(dest,'dds.csv'));
    end
    fprintf('ROS 2 %s, completed %d trials\n',scenario,idx);
end
bag=tempname(dest);writer=ros2bagwriter(bag);
for j=1:numel(records),write(writer,cmd,records{j}.header.stamp,records{j});end
clear writer
reader=ros2bagreader(bag);loaded=readMessages(reader);
assert(numel(loaded)==numel(records));
for j=1:numel(loaded)
    assert(isequal(loaded{j}.twist,records{j}.twist));
    loaded{j}.header.stamp=clockStamp(5000+j);
    send(ctrl,loaded{j});back=waitFor(act,loaded{j}.header.stamp);
    assert(isequal(back.twist,loaded{j}.twist));
end
fprintf('All %d recorded commands replayed through DDS.\n',numel(records));
assert(all(T.passed),'SELENE:watchdog','See results/v5/dds.csv');
end

function stamp=clockStamp(k)
stamp=struct('sec',int32(floor(k/20)),'nanosec',uint32(mod(k,20)*50000000));
end

function n=age(k,s)
n=k-20*double(s.sec)-double(s.nanosec)/50000000;
end

function m=waitFor(sub,stamp)
sw=tic;
while toc(sw)<1.5
    drawnow limitrate
    m=sub.LatestMessage;
    if ~isempty(m) && m.header.stamp.sec==stamp.sec && m.header.stamp.nanosec==stamp.nanosec,return;end
    pause(.001);
end
error('SELENE:ddsTimeout','Packet not received on %s.',sub.TopicName);
end
