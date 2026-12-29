function results=rosBenchmark()
%ROSBENCHMARK Compare the MATLAB detector with stored fixture answers.
% This benchmark excludes ROS, disk I/O, physics and landmark estimation.
root=setupSelene();
s=load(fullfile(root,'models','selene-v3.mat'),'model');
cases=["combined";"delayed";"pulse"];
data=zeros(3,6);
for i=1:numel(cases)
    path=fullfile(root,'portable','fixtures',cases(i));
    x=readmatrix(path+".csv",'NumHeaderLines',1);
    y=readmatrix(path+".expected.csv",'NumHeaderLines',1);
    [actual,stateBytes]=replay(x,s.model);
    err=max(abs(actual-y),[],'all');
    assert(err<1e-12 && isequal(actual(:,[1:4 9]),y(:,[1:4 9])),...
        'SELENE:parity','Mismatch for %s',cases(i));
    times=zeros(11,1);
    for batch=1:numel(times)
        clockStart=tic;
        for cycle=1:25
            output=replay(x,s.model);
        end
        times(batch)=toc(clockStart)*1e9/(25*size(x,1));
        assert(isequal(actual,output));
    end
    data(i,:)=[size(x,1),sum(actual(:,1)),sum(actual(:,4)),err,median(times),stateBytes];
end
results=array2table(data,'VariableNames',{'ticks','samples','alertTicks','maxError',...
    'medianNsPerTick','logicalStateBytes'});
results=addvars(results,cases,'Before',1,'NewVariableNames','recording');
folder=fullfile(root,'results','v5');
if ~isfolder(folder),mkdir(folder);end
writetable(results,fullfile(folder,'ros-matlab.csv'));
end

function [output,stateBytes]=replay(x,model)
output=zeros(size(x,1),9);
dt=.05;velocity=0;last=0;correction=nan;holdTick=-1;active=false;
window=zeros(11,4);deficits=zeros(11,1);
for k=1:size(x,1)
    if x(k,5)>0
        stamp=x(k,5);
        correction=x(k,6)/max(dt,stamp*dt-last*dt);
        last=stamp;
    end
    if last==0 || k*dt-last*dt>1.25,correction=nan;end
    window(1:10,:)=window(2:11,:);window(11,:)=x(k,1:4);
    deficits(1:10)=deficits(2:11);
    [velocity,deficits(11)]=v3.advanceIMU(velocity,window(11,:),dt);
    if mod(k,5)==0
        ix=max(2,12-k):11;
        f=v3.features(window(ix,:),deficits(ix),correction,.58);
        raw=treePredict(model,f);onset=k>10 && v3.onset(window,dt);
        if raw || onset,holdTick=k+16;end
        active=k<=holdTick;
        output(k,:)=[1 raw onset active f];
    end
    output(k,4)=active;
end
if nargout>1
    vars=whos('velocity','last','correction','holdTick','active','window','deficits','k');
    stateBytes=sum([vars.bytes]);
end
end
