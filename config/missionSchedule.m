function a=missionSchedule(c,N)
% Simulator-only script, indexed by tick. Requested actions never set policy state.
t=(1:N)'*c.dt; name=c.condition;
a.patch=ismember(name,{'slip','combined','compound'});
a.hidden=(strcmp(name,'loss') & t>=7 & t<15) | (strcmp(name,'combined') & t>=7 & t<13) | ...
    (ismember(name,{'blackout','compound'}) & t>=5);
a.bias=.24*(strcmp(name,'drift') & t>=5);
a.slip=zeros(N,1); a.charge=ones(N,1);
a.panel=ismember(name,{'obstacle','combined'})*(t>=15);
if ismember(name,{'wall','compound'}),a.panel=2*(t>=6);end
if strcmp(name,'battery'),a.charge(t>=5)=.14;end
a.add=false(N,1);
[~,order]=sort([c.events.time]);
for j=order
    e=c.events(j); k=max(1,round(e.time/c.dt));
    switch char(e.kind)
        case 'obstacle'
            if k<=N,a.add(k)=true;end
        case 'slip', a.slip(k:end)=max(0,min(.9,e.value));
        case 'gyro', a.bias(k:end)=e.value;
        case 'landmarks', a.hidden(k:end)=~logical(e.value);
        case 'battery'
            if k<=N,a.charge(k)=max(0,min(1,e.value));end
        otherwise,error('SELENE:injection','Unknown event %s',e.kind)
    end
end
end
