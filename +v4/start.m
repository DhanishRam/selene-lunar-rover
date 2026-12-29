function p=start(m,c,P)
p.map=m;p.mode='drive';p.reason='launch';p.retries=0;p.pending=false;
p.stable=0;p.wait=0;p.drift=0;p.stopping='';p.stillSince=-inf;
p.cache=[];p.search=[];p.launch=true;p.energyCheck=0;
p=v4.plan(p,[m.start 0],c,v4.margin(P,c),false,0);
end
