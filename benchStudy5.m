function T=benchStudy5(n,mode)
%BENCHSTUDY5 Instrument the floating Simscape model and sweep 50 inputs.
% Distinct control settings, not independent terrain samples or traverses.
if nargin<1,n=50;end
if nargin<2,mode="settled";end
% Original window sampled the drop transient. Preserve the failed design.
onset=.60;pre=.45;final=3.0;file='simscape';step='bench-step';
if mode=="early"
    onset=.25;pre=.18;final=1.8;file='bench-early';step='bench-early-step';
elseif mode=="fine"
    n=5;file='bench-fine';step='bench-fine-step';
end
brakeAt=onset+.8;
root=setupSelene();dest=fullfile(root,'results','v5');
if ~isfolder(dest),mkdir(dest);end
model='selene5LunarBench';
assert(~bdIsLoaded(model),'Close the open SELENE bench first.');
load_system(fullfile(root,'models','v5',[model '.slx']));
cleanup=onCleanup(@()finish(model));
load_system('nesl_utility');
if isfield(get_param(model,'ObjectParameters'),'SimMechanicsOpenEditorOnUpdate')
    set_param(model,'SimMechanicsOpenEditorOnUpdate','off');
end
set_param(model,'StopTime',num2str(final));
if mode=="fine",set_param(model,'MaxStep','0.0005','RelTol','5e-6');end
for xyz='xyz'
    sensor(model,'free_base',['P' xyz 'SensePosition'],['travel' xyz],'m');
    sensor(model,'free_base',['P' xyz 'SenseVelocity'],['speed' xyz],'m/s');
end
sensor(model,'free_base','SphSensePosition','attitude','1');
names={'left_front','left_middle','left_rear','right_front','right_middle','right_rear'};
for k=1:6
    id=names{k};
    sensor(model,[id '_contact'],'SenseNormalForceMagnitude',[id '_N'],'N');
    logSignal(model,[model '/' id '_limit'],[id '_torque']);
    ref=[model '/' id '_reference'];err=[model '/' id '_error'];
    stop=[model '/' id '_brake'];mix=[model '/' id '_demand'];
    set_param(ref,'Time',num2str(onset));
    if ~ismember(k,[2 5]),set_param([model '/' id '_steering_reference'],'Time',num2str(onset));end
    add_block('simulink/Sources/Step',stop,'Time',num2str(brakeAt),'Before','0','After','2.5');
    add_block('simulink/Math Operations/Sum',mix,'Inputs','+-');
    delete_line(model,[id '_reference/1'],[id '_error/1']);
    wire(model,ref,mix,1);wire(model,stop,mix,2);wire(model,mix,err,1);
end
set_param(model,'FastRestart','on');
rows=cell(n,1);steers=[0 .12 -.12 .25 -.25];targets=[2.5 1 1.5 2 3 3.5 4 4.5 5 5.5];
for i=1:n
    angle=steers(1+mod(i-1,5));speed=targets(ceil(i/5));tic5=tic;
    for k=1:6
        head=[model '/' names{k}];
        set_param([head '_reference'],'After',num2str(speed));
        set_param([head '_brake'],'After',num2str(speed));
        if ~ismember(k,[2 5])
            set_param([head '_steering_reference'],'After',num2str(angle*sign(2-mod(k-1,3)-1)));
        end
    end
    out=sim(model);wall=toc(tic5);t=out.tout(:);N=zeros(numel(t),6);omega=N;tau=N;
    for k=1:6
        id=names{k};N(:,k)=read(out,[id '_N'],t);
        omega(:,k)=read(out,[id '_velocity_log'],t);tau(:,k)=read(out,[id '_torque'],t);
    end
    x=read(out,'travelx',t);y=read(out,'travely',t);z=read(out,'travelz',t);
    vx=read(out,'speedx',t);vy=read(out,'speedy',t);
    v=hypot(vx,vy);last=t>final-.15;loadN=sum(N,2);resting=t>pre & t<onset-.005;
    q=reshape(out.attitude.Data,4,[])';
    if size(out.attitude.Data,1)==numel(t),q=reshape(out.attitude.Data,[],4);end
    assert(size(q,1)==numel(t) && max(abs(vecnorm(q,2,2)-1))<1e-4);
    tilt=acosd(max(-1,min(1,1-2*(q(:,2).^2+q(:,3).^2))));
    work=trapz(t,sum(max(0,omega.*tau),2));
    [~,brake]=min(abs(t-brakeAt));
    settled=trapz(t(resting),loadN(resting))/range(t(resting));
    ok=t(end)>final-.001 && all(isfinite([omega tau N v x y z tilt]),'all') && ...
        abs(settled-27.2*1.62)<2.5 && max(tilt)<25 && max(abs(tau),[],'all')<=.9501 && ...
        x(end)>.03 && max(v(last))<.025 && min(mean(N(last,:),1))>0;
    rows{i}=struct('id',i,'targetRadSec',speed,'steeringRad',angle,'xM',x(end),...
        'yM',y(end),'verticalM',z(end),'peakSpeed',max(v),'endSpeed',v(end),...
        'brakingTravelM',sum(hypot(diff(x(brake:end)),diff(y(brake:end)))),...
        'preloadN',settled,'peakWheelN',max(N,[],'all'),'peakTorqueNm',max(abs(tau),[],'all'),...
        'peakTiltDeg',max(tilt),'positiveWorkJ',work,'estimatedWh',(8*t(end)+work/.78)/3600,...
        'wallSeconds',wall,'rtf',t(end)/wall,'passed',ok);
    T=struct2table(vertcat(rows{1:i}));writetable(T,fullfile(dest,[file '.csv']));
    if i==1
        disp(T);writetable(table(t,x,y,z,v,tilt,loadN,omega,N,tau),fullfile(dest,[step '.csv']));
    end
    if mod(i,5)==0,fprintf('Simscape %d/%d, passed %d\n',i,n,sum(T.passed));end
end
end
function x=read(out,key,t)
sig=out.get(key);x=sig.Data(:);assert(numel(x)==numel(t));
end
function sensor(model,source,parameter,name,unit)
block=[model '/' source];p=simscape.connectionPortProperties(block);
set_param(block,parameter,'on');p2=simscape.connectionPortProperties(block);
new=setdiff(string({p2.Name}),string({p.Name}));assert(isscalar(new));
c=add_block('nesl_utility/PS-Simulink Converter',[model '/' name '_SI'],'Unit',unit);
input=simscape.connectionPortProperties(c);
simscape.addConnection(block,new(1),c,input(1).Name);
logSignal(model,c,name);
end
function logSignal(model,source,name)
b=add_block('simulink/Sinks/To Workspace',[model '/' name '_record'],...
    'VariableName',name,'SaveFormat','Timeseries');
wire(model,source,b,1);
end
function wire(model,a,b,k)
p=get_param(a,'PortHandles');q=get_param(b,'PortHandles');
add_line(model,p.Outport(1),q.Inport(k),'autorouting','on');
end
function finish(model)
if bdIsLoaded(model)
    set_param(model,'FastRestart','off');close_system(model,0);
end
end
