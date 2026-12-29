function c=seleneConfig(seed,condition,method,rep)
if nargin<1,seed=901;end
if nargin<2,condition='combined';end
if nargin<3,method='C';end
if nargin<4,rep=1;end
c=roverConfig();
c.seed=seed; c.condition=char(condition); c.method=char(method); c.rep=rep;
c.noiseSeed=100*seed+rep; c.revision='SELENE-1.0.0';
c.detector='rule'; c.model=[]; c.events=struct('time',{},'kind',{},'value',{});
c.speed=.86; c.deadline=108; c.reserve=.10; c.stopWh=.012;
c.body=.38; c.rock=.41; c.margin=.16; c.slopeLimit=.52; c.lookout=5.3;
c.startWh=c.capacity; c.fixPeriod=1; c.controlPeriod=.1;
c.lostSlow=1.6; c.lostStop=4.2; c.maxWait=9; c.maxReplans=3;
c.entry=.165; c.exit=.075; c.alertHold=.8; c.labelThreshold=.20;
c.key='interactive';
end
