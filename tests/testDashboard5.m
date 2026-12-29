function testDashboard5()
root=setupSelene();dest=fullfile(root,'results','v5');if ~isfolder(dest),mkdir(dest);end
app=runSelene5();
cleanup=onCleanup(@()delete(app.figure));
app.scenario.Value='obstacle';
q=app.run();assert(strcmp(q.summary.outcome,'success') && q.summary.obstacle);
assert(strcmp(app.track.Enable,'on') && contains(app.status.Text,'SUCCESS'));
ix=find(q.flags(:,4),1);assert(~isempty(ix));
app.seek(ix);drawnow;
exportapp(app.figure,fullfile(dest,'mission-control.png'));
for view=["Mast","Overhead","Chase"]
    app.camera.Value=char(view);app.refresh();drawnow;
end
for overlay=["Elevation","Hazard","Slope"]
    app.layer.Value=char(overlay);app.overlay();drawnow;
end
app.seek(numel(q.t));assert(abs(app.track.Value-q.t(end))<1e-6);
app.tile.Value=1;q=app.run();assert(strcmp(q.summary.outcome,'noLaunch'));
assert(strcmp(app.track.Enable,'off'));
app.site.Value='synthetic';app.reset();app.tile.Value=6111;
app.plant.Value='light';app.scenario.Value='slip';
q=app.run();assert(~isempty(q.frames));app.seek(25);drawnow;
assert(contains(app.status.Text,'REPLAY'));
end
