function checkDashboard(id)
%CHECKDASHBOARD Exercise the installed app, its callbacks and rendered data.
app=runDemo();
cleanup=onCleanup(@()delete(app));
d=app.Console; ui=d.UI;
switch id
    case 61
        assert(isa(app,'SeleneDashboard') && isgraphics(app.UIFigure));
        assert(d.Tick==0 && isempty(ui.Obstacle.XData));
        assert(strcmp(ui.Decisions.Value{1},'Awaiting first tick'));
        push(ui.Run);
        started=tic;
        while d.Tick==0 && toc(started)<5,pause(.05);end
        assert(d.Tick>=2 && d.Clock.Period>=.1);
    case 62
        push(ui.Run);pause(.25);push(ui.Pause);
        k=d.Tick;pause(.24);
        assert(strcmp(d.Clock.Running,'off') && d.Tick==k);
    case 63
        push(ui.Step);
        assert(d.Tick==1 && strcmp(d.Clock.Running,'off'));
        assert(contains(ui.ClockText.Text,'0.05') && numel(ui.Track.XData)==2);
    case 64
        d.advance(155);push(ui.Inject(2));d.reveal(true);push(ui.Reset);
        assert(d.Tick==0 && isempty(d.Log.config.events) && ~d.Revealed);
        assert(isempty(d.UI.Actual.XData) && strcmp(ui.Mode.Text,'STANDBY'));
    case 65
        d.advance(40);
        original=d.Log;
        push(ui.Inject(4));
        assert(d.Tick==40 && strcmp(d.Log.config.events.kind,'battery'));
        assert(d.Log.config.events.time==41*original.config.dt);
        assert(isequaln(original.obs(1:40,:),d.Log.obs(1:40,:)));
        assert(~contains(strjoin(ui.Decisions.Value),'energy'));
        push(ui.Step);
        assert(contains(strjoin(ui.Requests.Value),'battery'));
        assert(d.Log.obs(41,9)<=.14*d.Log.config.capacity);
        % At exactly 6 s, a scripted full wall takes priority over the request.
        d.loadMission(seleneConfig(901,'wall'));d.advance(119);
        push(ui.Inject(1));push(ui.Step);
        assert(d.Tick==120 && d.Log.config.events.time==6);
        assert(contains(strjoin(ui.Requests.Value),'obstacle'));
        assert(strcmp(d.Log.summary.outcome,'abort') && strcmp(d.Log.summary.reason,'no route'));
    case 66
        d.advance(20);push(ui.Inject(5));d.advance(80);
        push(ui.Inject(6));push(ui.Inject(2));d.advance(20);
        previous=d.Log;push(ui.Replay);push(ui.Pause);
        assert(isequaln(previous,d.Log));
        assert(~contains(strjoin(ui.Requests.Value),'landmarks'));
        d.advance(120-d.Tick);
        assert(numel(ui.Requests.Value)==3);
    case 67
        d.advance(280);before=d.Log;
        ui.Truth.Value=true; ui.Truth.ValueChangedFcn(ui.Truth,[]);
        assert(isequal(ui.Actual.XData(2:end)',before.truth(1:280,1)));
        ui.Truth.Value=false; ui.Truth.ValueChangedFcn(ui.Truth,[]);
        assert(isempty(ui.Actual.XData) && isequaln(before,d.Log) && d.Tick==280);
    case 68
        d.advance(220);v=d.Log.cov(d.Tick,:);
        offset=[ui.Ellipse.XData(:) ui.Ellipse.YData(:)]-d.Log.estimate(d.Tick,1:2);
        distance=sum((offset/[v(1) v(2);v(2) v(3)]).*offset,2);
        assert(numel(distance)>20 && max(abs(distance+2*log(.05)))<1e-7);
    case 69
        d.advance(280);
        times=flipud(cellfun(@(s)sscanf(s,'%f',1),ui.Decisions.Value));
        logged=[d.Log.events.time];
        expected=logged(logged<=d.Log.t(280));
        assert(issorted(times) && numel(times)==numel(expected) && all(abs(times(:)'-expected)<1e-9));
        assert(isempty(ui.Obstacle.XData));
        d.advance(numel(d.Log.t));
        assert(numel(ui.Decisions.Value)==numel(logged) && ~isempty(ui.Obstacle.XData));
    case 70
        d.advance(30);push(ui.Inject(1));push(ui.Inject(3));
        headless=runMission(d.Log.config);
        d.advance(numel(headless.t));
        assert(isequaln(headless,d.Log));
        assert(strcmp(ui.Status.Text,upper(headless.summary.outcome)));
        assert(isequal(ui.Track.YData(2:end)',headless.estimate(:,2)));
    otherwise
        error('SELENE:testID','Unexpected dashboard test %d',id);
end
end

function push(button)
button.ButtonPushedFcn(button,[]);
end
