function [x,P,w,ok,drift,corr,history]=estimate(x,P,w,z,L,c,history,k,stamp)
%ESTIMATE Update the current EKF from a timestamped landmark observation.
% k is the arrival tick. stamp is the acquisition tick, or 0 for no fix.
% Supply history=[] on the first call and retain the returned ring.
% Each acquisition tick admits one packet. Accepted stamps must increase.
if isempty(history)
    assert(isscalar(c.dt)&&isfinite(c.dt)&&c.dt>0,...
        'SELENE:estimateClock','Expected a positive, finite sample period.')
    n=1+floor(2/c.dt+1e-9); % Current tick and up to two seconds of history.
    history=struct('dt',c.dt,'k',k-1,'first',k,'lastAccepted',0,...
        'status','none','seen',false(1,n),'motion',zeros(n,3),...
        'x',zeros(4,n),'P',zeros(4,4,n),'w',zeros(n,3));
end
assert(k==history.k+1&&k>=1&&k==fix(k)&&isfinite(k)&&c.dt==history.dt,...
    'SELENE:estimateClock','Expected consecutive positive ticks at a fixed sample period.')
history.k=k;
n=numel(history.seen);
i=1+mod(k-1,n);
history.seen(i)=false;
history.motion(i,:)=z(1:3);
% Save the prior so a late fix can use the original prediction and gate.
history.x(:,i)=x; history.P(:,:,i)=P; history.w(i,:)=w;
history.status=packetStatus(stamp,z,L,history);
if strcmp(history.status,'pending')
    j=1+mod(stamp-1,n);
    history.seen(j)=true;
    % Only motion readings at acquisition and the delivered fix enter
    % this historical update. The other sensor channels are unused.
    packet=[history.motion(j,:) 0 z(5:7) 0 0];
    [xf,Pf,wf,ok,drift,corr]=estimateStep(history.x(:,j),history.P(:,:,j),...
        history.w(j,:),packet,L,c);
    if ok
        history.status='accepted';
        history.lastAccepted=stamp;
        x=xf; P=Pf; w=wf;
        % No accepted corrections can follow this stamp. Refresh *every*
        % intervening prior, since a later packet may overlap this replay.
        for tick=stamp+1:k
            j=1+mod(tick-1,n);
            history.x(:,j)=x; history.P(:,:,j)=P; history.w(j,:)=w;
            motion=[history.motion(j,:) 0 0 nan nan 0 0];
            [x,P,w,~,drift]=estimateStep(x,P,w,motion,L,c);
        end
        return
    end
    history.status='rejected';
    if stamp==k
        x=xf; P=Pf; w=wf;
        return
    end
end
% A rejected historical innovation leaves every prior untouched.
z(5:7)=[0 nan nan];
[x,P,w,ok,drift,corr]=estimateStep(x,P,w,z,L,c);
end

function status=packetStatus(stamp,z,L,h)
if isequal(stamp,0)&&z(5)==0
    status='none';
elseif ~isnumeric(stamp)||~isscalar(stamp)||~isreal(stamp)||~isfinite(stamp)||stamp<=0||stamp~=fix(stamp)||...
        ~isreal(z(5:7))||~all(isfinite(z(5:7)))||z(5)<1||z(5)>size(L,1)||z(5)~=fix(z(5))||z(6)<0
    status='invalid';
elseif stamp>h.k
    status='future';
elseif stamp<h.first||h.k-stamp>=numel(h.seen)
    status='stale';
elseif h.seen(1+mod(stamp-1,numel(h.seen)))
    status='duplicate';
elseif stamp<h.lastAccepted
    status='outOfOrder';
else
    status='pending';
end
end
