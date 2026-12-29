function checkConsole3()
%CHECKCONSOLE3 Exercise dashboard selection, reset, scans and legacy replay.
c=selene3Config(6111,'obstacle','rule','varied');
c.speed=.81; c.v3.wheelRatio=.95;
app=runDemo(c);
cleanup=onCleanup(@()delete(app));
d=app.Console; ui=d.UI;
assert(isequaln(d.Log,runMission(c))&&isequaln(d.Log.map,variableTerrain(c)))
assert(strcmp(ui.Terrain.Value,'varied')&&strcmp(ui.Detector.Value,'rule'))
assert(strcmp(ui.ActiveDetector.Text,'FIXED RULE')&&isempty(ui.Obstacle.XData))

% At every scan or replan show exactly the occupied cells known by then.
plans=d.Log.plans;
times=unique([plans.time]);
assert(numel(times)>2)
for t=times(2:end)
    index=find([plans.time]<=t,1,'last');
    tick=round(t/c.dt);
    d.advance(tick-d.Tick);
    assert(isequal([ui.Obstacle.XData(:) ui.Obstacle.YData(:)],plans(index).panel))
end
assert(numel(unique(ui.Obstacle.XData))==2)

d.reset();d.advance(10);d.inject('slip',.4);d.reveal(true);
ui.Reset.ButtonPushedFcn(ui.Reset,[]);
assert(d.Tick==0&&~d.Revealed&&isequaln(d.Log.config,c))
select(ui.Detector,'tree');
assert(strcmp(ui.ActiveDetector.Text,'TREE + GUARD')&&~d.Log.summary.fallback)
assert(isequaln(d.Log,runMission(selene3Config(6111,'obstacle','tree','varied'))))
select(ui.Terrain,'classic');select(ui.Seed,901);select(ui.Scenario,'combined');
assert(isequaln(d.Log.config,selene3Config(901,'combined','tree','classic')))
select(ui.Detector,'rule');
assert(strcmp(ui.ActiveDetector.Text,'FIXED RULE')&&strcmp(d.Log.config.detector,'rule'))

% An unavailable tree must be visibly distinguished from a legacy replay.
legacy=seleneConfig(); legacy.detector='tree';
d.loadMission(legacy);
assert(strcmp(ui.Detector.Value,'tree')&&strcmp(ui.ActiveDetector.Text,'RULE FALLBACK'))
fixture=load(fullfile(fileparts(mfilename('fullpath')),'fixtures','v2','slipTree.mat'),'model');
legacy.model=fixture.model;
d.loadMission(legacy);d.advance(11);d.inject('battery',.14);
original=d.Log;d.replay();d.pauseRun();
assert(strcmp(ui.ActiveDetector.Text,'LEGACY TREE')&&strcmp(ui.Terrain.Value,'classic'))
assert(isequaln(original,d.Log))
end

function select(control,value)
control.Value=value;
control.ValueChangedFcn(control,[]);
end
