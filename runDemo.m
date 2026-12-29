function app=runDemo(c)
%RUNDEMO Open SELENE Mission Control, paused at the launch point.
% Use runDemo(selene4Config()) for the two-barrier combined challenge.
setupSelene();
app=SeleneDashboard();
if nargin==0,c=selene4Config(901,'combined','rule','classic');end
if ~isequaln(c,app.Console.Log.config)
    try
        app.Console.loadMission(c);
    catch err
        delete(app);
        rethrow(err)
    end
end
if nargout==0,clear app;end
end
