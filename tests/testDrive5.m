function testDrive5()
c=selene5Config();q=runMission(c);disp(q.summary);
assert(strcmp(q.summary.outcome,'success') && q.summary.gap>.16);
assert(all(q.fixStamp(q.obs(:,5)>0)==find(q.obs(:,5)>0)-2));
assert(isempty(intersect(fieldnames(onboardInputs(c,q.map)),{'poll','onFrame','events','site','seed'})));
b=runMission(selene5Config('Site01',1));assert(strcmp(b.summary.outcome,'noLaunch') && isempty(b.t));
c.startWh=.09;b=runMission(c);assert(strcmp(b.summary.outcome,'abort') && ~any(b.commands,'all'));
c=selene5Config();c.poll=@()'stop';b=runMission(c);
assert(strcmp(b.summary.outcome,'abort') && ~any(b.commands,'all'));
c=selene5Config('Site01',13,'nominal','rule','six');b=runMission(c);disp(b.summary);
assert(numel(b.frames)>10 && all(isfinite(b.truth),'all') && b.frames{end}.body.parked);
assert(all(cellfun(@(f)numel(f.scan)==31 && numel(f.body.omega)==6,b.frames)));
c=selene5Config('synthetic',6111,'combined','tree');r=runMission(c);
assert(r.summary.restarts==0 && r.summary.gap>0 && ~r.summary.fallback);
r=v5.scan([0 0 0],[1.59 0],zeros(1,31));
assert(abs(r(16)-1)<1e-10 && r(1)==4 && r(31)==4);
end
