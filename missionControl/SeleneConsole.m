classdef SeleneConsole < handle
    % Playback and instrumentation. Only runMission advances rover physics.
    properties (SetAccess=private)
        Log
        Tick=0
        Clock
        UI
        Revealed=false
        Pending=[]
    end

    properties (Constant,Access=private)
        Ink=[.92 .96 1]
        Muted=[.64 .73 .83]
        Teal=[.25 .93 .81]
        Gold=[1 .76 .37]
        Night=[.04 .07 .11]
        Panel=[.075 .125 .185]
        Button=[.145 .216 .30]
    end

    methods
        function d=SeleneConsole(host,c)
            d.build(host);
            d.Clock=timer('ExecutionMode','fixedSpacing','Period',.1,...
                'TimerFcn',@(~,~)d.advance(4),'Name','SELENE playback');
            host.DeleteFcn=@(~,~)delete(d);
            d.loadMission(c);
        end

        function delete(d)
            if ~isempty(d.Clock) && isvalid(d.Clock)
                stop(d.Clock); delete(d.Clock);
            end
        end

        function loadMission(d,c)
            d.pauseRun();
            result=runMission(c);
            d.Log=result; d.Tick=0; d.Pending=[];
            d.UI.Seed.Value=c.seed; d.UI.Scenario.Value=c.condition;
            d.UI.Terrain.Value='classic';
            if isfield(c,'v3'),d.UI.Terrain.Value=c.v3.terrain;end
            d.UI.Detector.Value=c.detector;
            d.UI.Brand.Text='SELENE';
            if isfield(c,'v4'),d.UI.Brand.Text='SELENE 4';end
            d.UI.ActiveDetector.FontColor=d.Teal;
            if result.summary.fallback
                d.UI.ActiveDetector.Text='RULE FALLBACK';
                d.UI.ActiveDetector.FontColor=d.Gold;
            elseif strcmp(c.detector,'rule')
                d.UI.ActiveDetector.Text='FIXED RULE';
            elseif modelAvailable(c.model)
                d.UI.ActiveDetector.Text='LEGACY TREE';
            elseif isfield(c,'onsetGuard') && c.onsetGuard
                d.UI.ActiveDetector.Text='TREE + GUARD';
            else
                d.UI.ActiveDetector.Text='V3 TREE';
            end
            d.Revealed=false; d.UI.Truth.Value=false;
            d.drawTerrain();
            d.render();
        end

        function play(d)
            if d.Tick<numel(d.Log.t) && strcmp(d.Clock.Running,'off')
                start(d.Clock);
            end
        end

        function pauseRun(d)
            stop(d.Clock);
            d.renderStatus();
        end

        function advance(d,n)
            d.Tick=min(d.Tick+n,numel(d.Log.t));
            if d.Tick==numel(d.Log.t),stop(d.Clock);end
            if ~isempty(d.Pending) && d.Pending<=d.Tick,d.Pending=[];end
            d.render();
        end

        function step(d)
            d.pauseRun(); d.advance(1);
        end

        function reset(d)
            % Clear requests without changing the loaded model or settings.
            c=d.Log.config;
            c.events=c.events([]);
            d.loadMission(c);
        end

        function replay(d)
            % Recompute the recorded scenario and operator timeline.
            d.loadMission(d.Log.config); d.play();
        end

        function reveal(d,value)
            d.Revealed=logical(value); d.UI.Truth.Value=d.Revealed;
            d.render();
        end

        function inject(d,kind,value)
            if d.Tick==numel(d.Log.t),return;end
            resume=strcmp(d.Clock.Running,'on'); d.pauseRun();
            c=d.Log.config;
            c.events(end+1)=struct('time',(d.Tick+1)*c.dt,'kind',kind,'value',value);
            [~,order]=sort([c.events.time]); c.events=c.events(order);
            result=runMission(c);
            d.Log=result; d.Pending=d.Tick+1;
            d.render();
            if resume,d.play();end
        end
    end

    methods (Access=private)
        function selectMission(d)
            ui=d.UI;
            factory=@selene3Config;
            if isfield(d.Log.config,'v4'),factory=@selene4Config;end
            fresh=factory(ui.Seed.Value,ui.Scenario.Value,ui.Detector.Value,ui.Terrain.Value);
            previous=d.Log.config;
            % A detector comparison should preserve timing, noise, budget
            % and any injected faults on the same v4 drive.
            if isfield(previous,'v4') && ~strcmp(previous.detector,fresh.detector) && ...
                    previous.seed==fresh.seed && strcmp(previous.condition,fresh.condition) && ...
                    strcmp(previous.v3.terrain,fresh.v3.terrain)
                previous.model=fresh.model;previous.detector=fresh.detector;
                if isfield(fresh,'onsetGuard')
                    previous.onsetGuard=fresh.onsetGuard;
                elseif isfield(previous,'onsetGuard')
                    previous=rmfield(previous,'onsetGuard');
                end
                fresh=previous;
            end
            d.loadMission(fresh);
        end

        function build(d,host)
            main=d.grid(host,{'2x','1x'},{48,'1x',175},d.Night,12);
            main.RowSpacing=12; main.ColumnSpacing=12;
            top=d.grid(main,{135,404,'1x',71,71,71,71,71,102},{'1x'},d.Night,0);
            top.Layout.Column=[1 2]; top.ColumnSpacing=7;
            d.UI.Brand=d.label(top,'SELENE',22,d.Teal);
            settings=d.grid(top,{118,76,92,'1x'},{14,'1x'},d.Night,0);
            settings.RowSpacing=3; settings.ColumnSpacing=8;
            d.label(settings,'SCENARIO',11,d.Muted);
            d.label(settings,'SEED',11,d.Muted);
            d.label(settings,'TERRAIN',11,d.Muted);
            d.label(settings,'DETECTOR',11,d.Muted);
            options={'FontColor',d.Ink,'BackgroundColor',d.Button,...
                'ValueChangedFcn',@(~,~)d.selectMission()};
            d.UI.Scenario=uidropdown(settings,'Items',{'combined','nominal','slip','loss',...
                'obstacle','wall','blackout','drift','compound','battery'},...
                options{:});
            % sensorNoise uses 13*(100*seed+1)+j with j up to 9.
            maxSeed=floor((double(intmax('uint32'))-22)/1300);
            d.UI.Seed=uieditfield(settings,'numeric','Limits',[0 maxSeed],...
                'RoundFractionalValues','on','ValueDisplayFormat','%.0f',options{:});
            d.UI.Terrain=uidropdown(settings,'Items',{'classic','varied'},options{:},...
                'Tooltip','Varied terrain changes the endpoints and allows 165 s and 0.75 Wh.');
            d.UI.Detector=uidropdown(settings,'Items',{'rule','tree'},options{:},...
                'Tooltip','Tree uses the v3 sensor model plus a braking onset check. Status shows the active detector.');
            d.UI.Status=d.label(top,'READY',13,d.Teal);
            d.UI.Status.HorizontalAlignment='center';
            d.UI.Run=d.button(top,'Run',@()d.play());
            d.UI.Run.BackgroundColor=d.Teal; d.UI.Run.FontColor=d.Night;
            d.UI.Pause=d.button(top,'Pause',@()d.pauseRun());
            d.UI.Step=d.button(top,'Step',@()d.step());
            d.UI.Reset=d.button(top,'Reset',@()d.reset());
            d.UI.Replay=d.button(top,'Replay',@()d.replay());
            d.UI.Truth=uicheckbox(top,'Text','Show truth','FontColor',d.Gold,...
                'ValueChangedFcn',@(s,~)d.reveal(s.Value));

            map=d.grid(main,{'1x'},{24,'1x',20},d.Panel,14);
            hud=d.grid(map,{'1x',144,148},{24},d.Panel,0);
            d.label(hud,'TRAVERSE    /    LOCAL GRID   (m)',13,d.Ink);
            d.UI.ClockText=d.label(hud,'',15,d.Teal);
            d.UI.TickText=d.label(hud,'',13,d.Muted);
            d.UI.TickText.HorizontalAlignment='right';
            d.UI.Map=uiaxes(map,'Color',d.Night,'FontSize',11,'XColor',d.Muted,'YColor',d.Muted);
            d.UI.Map.Toolbar.Visible='off'; disableDefaultInteractivity(d.UI.Map);
            key=d.grid(map,{'1x','1.1x','1x','1.2x','1.15x','1.4x'},{20},d.Panel,0);
            d.label(key,'- -   Plan',12,[.83 .87 1]);
            d.label(key,'━━   Estimate',12,d.Teal);
            d.label(key,'━━   Truth',12,d.Gold);
            d.label(key,'○   95% ellipse',12,[.89 .7 1]);
            d.label(key,'△   Landmark',12,[.52 .8 1]);
            d.label(key,'■   Occupied',12,[1 .59 .45]);

            side=d.grid(main,{'1x'},{20,34,22,1,22,13,21,1,21,'1x'},d.Panel,16);
            side.RowSpacing=7;
            status=d.grid(side,{'1x','1x'},{20},d.Panel,0);
            d.label(status,'ROVER STATUS',13,d.Muted);
            d.UI.ActiveDetector=d.label(status,'',13,d.Teal);
            d.UI.ActiveDetector.HorizontalAlignment='right';
            d.UI.Mode=d.label(side,'',25,d.Ink);
            d.UI.Alerts=d.label(side,'',13,d.Gold);
            d.divider(side);
            d.UI.Energy=d.label(side,'',15,d.Ink);
            bar=uipanel(side,'BackgroundColor',d.Button,'BorderType','none',...
                'AutoResizeChildren','off');
            d.UI.Charge=uipanel(bar,'Units','normalized','Position',[0 0 1 1],...
                'BorderType','none','BackgroundColor',d.Teal);
            d.UI.Reserve=uipanel(bar,'Units','normalized','Position',[.1 0 .008 1],...
                'BorderType','none','BackgroundColor',d.Night);
            d.UI.Power=d.label(side,'',13,d.Muted);
            d.divider(side);
            d.UI.Telemetry=d.label(side,'TELEMETRY',13,d.Muted);
            names={'Position  /  X, Y','Heading','Goal range','95% major radius',...
                'Wheel rims  /  L, R','Yaw rate','Acceleration','Forward clearance',...
                'Last landmark','Range  /  bearing'};
            metrics=d.grid(side,{'1x','1.25x'},repmat({'1x'},1,numel(names)),d.Panel,0);
            metrics.RowSpacing=1;
            for j=1:numel(names)
                d.label(metrics,names{j},13,d.Muted);
                h=d.label(metrics,'',13,d.Ink);
                h.HorizontalAlignment='right'; h.FontName='Menlo'; d.UI.Metrics(j)=h;
            end

            history=d.grid(main,{'1.35x','1x'},{21,'1x'},d.Panel,13);
            d.UI.DecisionTitle=d.label(history,'ROVER DECISIONS',13,d.Ink);
            d.label(history,'OPERATOR REQUESTS    /    LATEST FIRST',12,d.Ink);
            d.UI.Decisions=d.logBox(history);
            d.UI.Requests=d.logBox(history);
            actions=d.grid(main,{'1x','1x'},{21,'1x','1x','1x'},d.Panel,13);
            title=d.label(actions,'INJECT AT NEXT TICK',13,d.Gold);
            title.Layout.Column=[1 2];
            names={'Add obstacle','Slip  +40%','Gyro  +0.24 rad/s','Battery to 14%',...
                'Hide landmarks','Restore landmarks'};
            types={'obstacle','slip','gyro','battery','landmarks','landmarks'};
            values=[1 .4 .24 .14 0 1];
            for j=1:numel(names)
                d.UI.Inject(j)=d.button(actions,names{j},@()d.inject(types{j},values(j)));
            end
        end

        function drawTerrain(d)
            m=d.Log.map; a=d.UI.Map; cla(a); hold(a,'on');
            % Hillshade from public elevations only. Avoid drawing unobserved faults.
            [x,y]=meshgrid(0:.05:36,0:.05:24);
            z=interp2(m.X,m.Y,m.z,x,y,'spline');
            [gx,gy]=gradient(z,.05);
            shade=max(0,min(1,.40+.4*z-.65*gx+.45*gy));
            rgb=cat(3,.055+.18*shade,.11+.26*shade,.17+.28*shade);
            image(a,[0 36],[0 24],rgb);
            contour(a,x,y,z,-1.2:.085:.5,'LineColor',[.295 .435 .515],'LineWidth',.36);
            a.YDir='normal'; a.DataAspectRatio=[1 1 1]; a.XLim=[0 36]; a.YLim=[0 24];
            a.XTick=0:4:36; a.YTick=0:4:24; grid(a,'on'); a.Layer='top';
            a.GridAlpha=.17; a.GridColor=d.Ink;
            rock=obstacles(m);
            rock=rock(all(rock>0 & rock<[36 24],2),:);
            plot(a,rock(:,1),rock(:,2),'s','Color',[.93 .57 .45],...
                'MarkerFaceColor',[.50 .30 .28],'MarkerSize',6);
            plot(a,m.landmarks(:,1),m.landmarks(:,2),'^','Color',[.52 .8 1],'MarkerSize',6);
            plot(a,m.start(1),m.start(2),'o','Color',d.Teal,'MarkerSize',10,'LineWidth',2);
            plot(a,m.goal(1),m.goal(2),'d','Color',d.Ink,'MarkerSize',11,'LineWidth',2);
            text(a,m.start(1),m.start(2)-1.4,'START','Color',d.Ink,'FontWeight','bold',...
                'HorizontalAlignment','center','FontSize',10);
            text(a,m.goal(1),m.goal(2)-1.4,'GOAL','Color',d.Ink,'FontWeight','bold',...
                'HorizontalAlignment','center','FontSize',10);
            d.UI.Obstacle=plot(a,nan,nan,'s','Color',[1 .55 .42],...
              'MarkerFaceColor',[.99 .40 .31],'MarkerSize',10);
            d.UI.Plan=plot(a,nan,nan,'--','Color',[.83 .87 1],'LineWidth',1.8);
            d.UI.Track=plot(a,nan,nan,'Color',d.Teal,'LineWidth',3.6);
            d.UI.Actual=plot(a,nan,nan,'Color',d.Gold,'LineWidth',1.8);
            d.UI.Rover=patch(a,nan,nan,d.Teal,'EdgeColor',d.Night,'LineWidth',1.3);
            d.UI.Ellipse=plot(a,nan,nan,'Color',[.89 .7 1],'LineWidth',2);
        end

        function renderStatus(d)
            if isempty(d.Log),return;end
            if d.Tick==numel(d.Log.t),status=upper(d.Log.summary.outcome);
            elseif strcmp(d.Clock.Running,'on'),status='RUNNING';
            elseif d.Tick>0,status='PAUSED';
            else,status='READY';
            end
            d.UI.Status.Text=status;
            enabled=matlab.lang.OnOffSwitchState(d.Tick<numel(d.Log.t));
            set(d.UI.Inject,'Enable',enabled);
            d.UI.Run.Enable=enabled; d.UI.Step.Enable=enabled;
        end

        function render(d)
            L=d.Log; k=d.Tick; c=L.config; t=k*c.dt; ui=d.UI;
            d.renderStatus();
            ui.Telemetry.Text='TELEMETRY';
            if isfield(L,'margin') && k>0
                repairs=nnz([L.search.time]<=t)-1;
                ui.Telemetry.Text=sprintf('MARGIN  %.2f m     /     ROUTE REPAIRS  %d',L.margin(k),repairs);
            end
            ui.ClockText.Text=sprintf('T  +  %06.2f s',t);
            ui.TickText.Text=sprintf('TICK  %04d',k);
            start=L.map.start;
            if k==0
                [x,P]=initialEstimate(L.map); pose=x(1:3)';
                flag=false(1,4); mode='Standby'; wh=c.startWh; watts=0;
                sensors=repmat({'—'},1,6);
            else
                pose=L.estimate(k,:); v=L.cov(k,:); P=[v(1) v(2);v(2) v(3)];
                flag=L.flags(k,:); mode=L.mode{k}; z=L.obs(k,:);
                wh=z(9); watts=L.power(k);
                sensors={sprintf('%.2f / %.2f m/s',z(1:2)),sprintf('%+.3f rad/s',z(3)),...
                    sprintf('%+.2f m/s²',z(4)),sprintf('%.2f m',z(8)),'None','—'};
                last=find(L.obs(1:k,5)>0,1,'last');
                if ~isempty(last)
                    acquired=last;
                    if isfield(L,'fixStamp'),acquired=L.fixStamp(last);end
                    sensors{5}=sprintf('#%02d   %.2f s ago',L.obs(last,5),(k-acquired)*c.dt);
                    sensors{6}=sprintf('%.2f m / %+.1f°',L.obs(last,6),rad2deg(L.obs(last,7)));
                end
            end
            plans=L.plans([L.plans.time]<=t);
            d.lineXY(ui.Plan,plans(end).path);
            panel=zeros(0,2);
            if flag(4),panel=plans(end).panel;end
            d.lineXY(ui.Obstacle,panel);
            d.lineXY(ui.Track,[start;L.estimate(1:k,1:2)]);
            if d.Revealed,d.lineXY(ui.Actual,[start;L.truth(1:k,1:2)]);
            else,d.lineXY(ui.Actual,zeros(0,2));end
            angle=pose(3); R=[cos(angle) -sin(angle);sin(angle) cos(angle)];
            rover=[.89 0;-.48 .49;-.22 0;-.48 -.49]*R'+pose(1:2);
            d.lineXY(ui.Rover,rover);
            [V,D]=eig(P(1:2,1:2)); radii=sqrt(max(0,diag(D))*(-2*log(.05)));
            theta=linspace(0,2*pi,65);
            ellipse=(V*diag(radii)*[cos(theta);sin(theta)])'+pose(1:2);
            d.lineXY(ui.Ellipse,ellipse);
            ui.Mode.Text=upper(mode);
            alerts={'Slip','Fix overdue','Gyro drift','Obstacle mapped'};
            if any(flag),ui.Alerts.Text=strjoin(alerts(flag),'   /   ');ui.Alerts.FontColor=d.Gold;
            else,ui.Alerts.Text='No active alerts';ui.Alerts.FontColor=d.Teal;end
            charge=wh/c.capacity;
            ui.Energy.Text=sprintf('BATTERY    %.1f%%      /      %.3f Wh',100*charge,wh);
            ui.Charge.Position(3)=max(eps,charge);ui.Reserve.Position(1)=c.reserve;
            if charge<.25,ui.Charge.BackgroundColor=d.Gold;else,ui.Charge.BackgroundColor=d.Teal;end
            ui.Power.Text=sprintf('Reserve  %.0f%%      /      Draw  %.1f W',100*c.reserve,watts);
            vals=[{sprintf('%.2f / %.2f m',pose(1:2)),sprintf('%+.1f°',rad2deg(angle)),...
                sprintf('%.2f m',norm(pose(1:2)-L.map.goal)),sprintf('%.3f m',max(radii))},sensors];
            for j=1:numel(vals),ui.Metrics(j).Text=vals{j};end
            history=L.events([L.events.time]<=t);
            ui.DecisionTitle.Text=sprintf('ROVER DECISIONS    /    %02d    /    LATEST FIRST',numel(history));
            decisions=arrayfun(@(e)sprintf('%06.2f  %-10s %s',e.time,upper(e.mode),e.reason),history,'UniformOutput',false);
            d.updateLog(ui.Decisions,decisions,'Awaiting first tick');
            req=c.events([c.events.time]<=t);
            requests=arrayfun(@(e)d.requestText(e),req,'UniformOutput',false);
            if ~isempty(d.Pending),requests{end+1}='Queued for next tick';end
            d.updateLog(ui.Requests,requests,'No manual requests');
        end

        function h=label(~,parent,txt,sizePt,color)
            h=uilabel(parent,'Text',txt,'FontSize',sizePt,'FontColor',color,'FontWeight','bold');
        end
        function h=button(d,parent,txt,action)
            h=uibutton(parent,'Text',txt,'BackgroundColor',d.Button,'FontColor',d.Ink,...
                'FontSize',13,'FontWeight','bold','ButtonPushedFcn',@(~,~)action());
        end
        function divider(d,parent)
            uipanel(parent,'BackgroundColor',d.Button,'BorderType','none');
        end
        function h=logBox(d,parent)
            h=uitextarea(parent,'Editable','off','FontName','Menlo','FontSize',12,...
                'WordWrap','off','BackgroundColor',d.Night,'FontColor',d.Ink);
        end
    end
    methods (Static,Access=private)
        function g=grid(parent,width,height,color,pad)
            g=uigridlayout(parent,[numel(height) numel(width)],'ColumnWidth',width,...
                'RowHeight',height,'BackgroundColor',color,'Padding',pad*ones(1,4),...
                'RowSpacing',6,'ColumnSpacing',6);
        end
        function lineXY(obj,points)
            set(obj,'XData',points(:,1),'YData',points(:,2));
        end
        function updateLog(obj,rows,idle)
            if isempty(rows),rows={idle};end
            rows=flipud(rows(:));
            if ~isequal(obj.Value,rows),obj.Value=rows;end
        end
        function txt=requestText(e)
            switch e.kind
                case 'obstacle',action='Add obstacle';
                case 'slip',action=sprintf('Slip +%.0f%%',100*e.value);
                case 'gyro',action=sprintf('Gyro %+.2f rad/s',e.value);
                case 'battery',action=sprintf('Limit battery to %.0f%%',100*e.value);
                case 'landmarks'
                    if e.value,action='Restore landmarks';else,action='Hide landmarks';end
            end
            txt=sprintf('%06.2f  %s',e.time,action);
        end
    end
end
