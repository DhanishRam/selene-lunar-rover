function checkConsole4()
c=v4.trial(4,6110,'delayed','tree');
app=runDemo(c);cleanup=onCleanup(@()delete(app));
d=app.Console;ui=d.UI;
assert(strcmp(ui.Brand.Text,'SELENE 4') && isequaln(d.Log,runMission(c)));
first=find(d.Log.obs(:,5)>0,1);
d.advance(first);
assert(contains(ui.Metrics(9).Text,'0.10 s ago'));
d.advance(numel(d.Log.t));
assert(contains(ui.Telemetry.Text,sprintf('REPAIRS  %d',d.Log.summary.replans)));
assert(strcmp(ui.Status.Text,'SUCCESS'));
ui.Detector.Value='rule';ui.Detector.ValueChangedFcn(ui.Detector,[]);
assert(d.Log.config.v4&&strcmp(d.Log.config.detector,'rule'));
assert(isequaln(d.Log.config,v4.trial(4,6110,'delayed','rule')));
d.advance(25);d.inject('battery',.14);d.reset();
assert(d.Tick==0&&d.Log.config.v4&&isempty(d.Log.config.events));
end
