function p=startPolicy(m,c)
p.map=m; p.mode='drive'; p.reason='launch'; p.retries=0; p.pending=false;
p.stable=0; p.wait=0; p.drift=0; p.stopping=''; p.stillSince=-inf; p.energyCheck=0;
[p.route,p.wh,p.length]=energyRoute(m,[m.start 0],c);
p.index=min(2,size(p.route,1)); p.lastPlan=0;
end
