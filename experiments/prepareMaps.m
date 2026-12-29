function checks=prepareMaps(M)
seeds=unique(M.seed); rows=zeros(numel(seeds),6);
for i=1:numel(seeds)
    c=seleneConfig(seeds(i)); [m,h]=seededTerrain(c);
    [p,wh,len]=energyRoute(m,[m.start 0],c);
    [detour,alt,d]=energyRoute(addPanel(m,h.panel),[m.start 0],c);
    assert(~isempty(p)&&~isempty(detour),'SELENE:invalid','No route on seed %d',c.seed)
    refTime=d/.75+3*size(detour,1)+12;
    refWh=alt+(refTime-d/c.speed)*c.idleW/3600;
    assert(refTime<c.deadline&&refWh+c.stopWh<(1-c.reserve)*c.capacity,'Infeasible budget for seed %d',c.seed)
    rows(i,:)=[c.seed len wh d refTime refWh];
end
checks=array2table(rows,'VariableNames',{'seed','distance','expectedWh','detour','timeBound','detourWh'});
end
