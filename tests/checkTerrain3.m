function metrics=checkTerrain3()
%CHECKTERRAIN3 Validate varied maps and successive complete-panel replans.
% Run after setupSelene. Does not call the mission engine or save results.
seeds=(6101:6112)';
rows=zeros(numel(seeds),13);
previous=rng;
for k=1:numel(seeds)
    c=seleneConfig(seeds(k),'obstacle','C');
    c.deadline=165; c.capacity=.75; c.startWh=c.capacity;
    [m,h]=variableTerrain(c);
    [same,hidden]=variableTerrain(seleneConfig(c.seed,'combined','A',2));
    assert(isequal(m,same)&&isequal(h,hidden)&&isequal(previous,rng))
    assert(isempty(intersect(fieldnames(m),fieldnames(h))))
    [x,y]=meshgrid(0:36,0:24);
    assert(isequal(m.X,x)&&isequal(m.Y,y)&&isequal(size(h.traction),size(x)))
    [gx,gy]=gradient(m.z);
    assert(isequal(m.slope,hypot(gx,gy))&&any(m.slope(:)>=c.slopeLimit))
    assert(isequal(m.blocked,m.rocks|m.slope>=c.slopeLimit|x==0|x==36|y==0|y==24))
    assert(all(isfinite(m.penalty(:))&m.penalty(:)>=0)&&all(h.traction(:)>=0&h.traction(:)<1))
    assert(iscell(h.panels)&&numel(h.panels)==2&&isequal(h.panel,h.panels{1}))
    assert(h.panels{2}(1,1)-h.panels{1}(1,1)>=10)
    assert(isequal(h.wall,[repmat(h.panel(1,1),25,1) (0:24)']))
    assert(isempty(energyRoute(addPanel(m,h.wall),[m.start 0],c)))

    % Check paths from launch for every knowledge state. Also drive an
    % ideal grid trace up to each first visible cell before replanning.
    pose=[m.start 0]; map=m; trip=zeros(0,2); lengths=zeros(1,3);
    for stage=1:3
        [route,wh,d]=energyRoute(map,[m.start 0],c);
        assert(isfinite(wh)&&wh+c.stopWh<(1-c.reserve)*c.capacity)
        fromStart=sample(route,map,m.start);
        assert(d==size(fromStart,1)-1)
        lengths(stage)=d;
        if stage==1
            assert(route(2,1)>=m.start(1)+5&&route(2,2)==m.start(2))
            initialTurns=size(route,1)-2;
        end
        [route,wh]=energyRoute(map,pose,c);
        assert(isfinite(wh))
        points=sample(route,map,pose(1:2));
        if stage==3,trip=[trip;points];break;end %#ok<AGROW>
        panel=h.panels{stage};
        assert(all(panel==fix(panel)&panel>0&panel<[36 24],'all'))
        assert(all(diff(panel)==[0 1],'all')&&any(ismember(panel,points,'rows')))
        assert(segmentClearance(panel(1,:),panel(end,:),obstacles(m),2)>=0)
        distances=hypot(points(:,1)-panel(:,1)',points(:,2)-panel(:,2)');
        i=find(min(distances,[],2)<=c.lookout,1);
        assert(i>1&&min(distances(i,:))>c.body+c.rock+c.margin)
        trip=[trip;points(1:i-1,:)]; %#ok<AGROW>
        heading=points(i,:)-points(i-1,:);
        pose=[points(i,:) atan2(heading(2),heading(1))];
        map=addPanel(m,vertcat(h.panels{1:stage}));
    end
    [turns,seconds,wh]=budget(trip,m,c);
    assert(seconds<c.deadline&&wh+c.stopWh<(1-c.reserve)*c.capacity)
    rows(k,:)=[m.start m.goal lengths(1) initialTurns lengths(2:3) ...
        size(trip,1)-1 turns seconds wh nnz(m.blocked)];
end
metrics=array2table([seeds rows],'VariableNames',{'seed','startX','startY','goalX','goalY',...
    'initialM','initialTurns','onePanelM','bothPanelsM','travelM','turns','seconds','wh','blocked'});
assert(height(unique(metrics(:,{'startX','startY'})))>=6&&height(unique(metrics(:,{'goalX','goalY'})))>=6)
assert(numel(unique(metrics.initialM))>=5&&numel(unique(metrics.initialTurns))>=3)
assert(numel(unique(metrics.travelM-metrics.initialM))>=3&&numel(unique(metrics.turns))>=3)
assert(numel(unique(metrics.blocked))>=6)
end

function xy=sample(route,map,start)
assert(~isempty(route)&&isequal(route(1,:),start)&&isequal(route(end,:),map.goal))
legs=abs(diff(route));
assert(all(sum(legs>0,2)==1))
knots=[0;cumsum(sum(legs,2))];
xy=interp1(knots,route,(0:knots(end))');
assert(all(abs(xy-round(xy))<1e-10,'all'))
xy=round(xy);
assert(all(sum(abs(diff(xy)),2)==1))
rocks=obstacles(map);
for j=2:size(route,1)
    assert(segmentClearance(route(j-1,:),route(j,:),rocks,2)>=0)
end
end

function [turns,seconds,wh]=budget(xy,m,c)
% Screening estimate on concatenated legs, including the approach to each
% panel. Include the same per-turn surcharge as energyRoute.
heading=atan2(diff(xy(:,2)),diff(xy(:,1)));
angles=abs(diff(heading)); angles=min(angles,2*pi-angles);
turns=nnz(angles);
seconds=(size(xy,1)-1)/.75+3*(turns+2)+18;
idx=sub2ind(size(m.z),xy(:,2)+1,xy(:,1)+1);
force=6+8*m.penalty(idx(2:end))+9*max(0,diff(m.z(idx)))+2*c.slipW*.035;
wh=(sum(force)+c.idleW*seconds+c.turnW*sum(angles))/3600+.004*turns;
end
