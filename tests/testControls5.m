function testControls5()
%TESTCONTROLS5 Exercise live UI callbacks with event-loop scheduling enabled.
app=runSelene5();app.rate.Value=5;
pulse=timer('ExecutionMode','fixedSpacing','Period',.15);
% The timer retains its callback workspace. Keep its cleanup in the caller.
cleanup=onCleanup(@()dispose(pulse,app.figure));
exercise(app,pulse);
clear cleanup
assert(~isvalid(pulse) && ~isvalid(app.figure));
end
function exercise(app,pulse)
stage=0;holdValue=0;problem=[];phase="stop";
pulse.TimerFcn=@act;
start(pulse);
push(app.launchButton);
stop(pulse);check();
assert(stage==3 && contains(app.status.Text,'operator stop'));
assert(strcmp(app.launchButton.Enable,'on') && strcmp(app.stopButton.Enable,'off'));
phase="replay";stage=0;app.seek(1);
start(pulse);push(app.replayButton);stop(pulse);check();
assert(stage==1 && strcmp(app.replayButton.Enable,'on'));
phase="inject";stage=0;app.fault.Value='battery';
start(pulse);push(app.launchButton);stop(pulse);check();
assert(stage==1 && contains(app.status.Text,'energy reserve'));
assert(strcmp(app.injectButton.Enable,'off') && strcmp(app.track.Enable,'on'));
fprintf('Live pause, resume, operator stop, replay stop and battery injection passed.\n');
    function check()
        if ~isempty(problem),rethrow(problem);end
    end
    function act(~,~)
        try
            if ~strcmp(app.stopButton.Enable,'on'),return;end
            switch phase
                case "stop"
                    if stage==0 && app.track.Value>=2
                        push(app.pauseButton);holdValue=app.track.Value;stage=1;
                    elseif stage==1
                        assert(strcmp(app.pauseButton.Text,'Resume') && app.track.Value==holdValue);
                        push(app.pauseButton);stage=2;
                    elseif stage==2 && app.track.Value>holdValue
                        push(app.stopButton);stage=3;
                    end
                case "replay"
                    if stage==0 && app.track.Value>.05
                        push(app.stopButton);stage=1;
                    end
                case "inject"
                    if stage==0 && app.track.Value>=1
                        push(app.injectButton);stage=1;
                    end
            end
        catch issue
            problem=issue;app.stop();
        end
    end
end
function push(button)
assert(strcmp(button.Enable,'on'));
callback=button.ButtonPushedFcn;callback(button,[]);
end
function dispose(pulse,fig)
if isvalid(pulse),stop(pulse);delete(pulse);end
if isvalid(fig),delete(fig);end
end
