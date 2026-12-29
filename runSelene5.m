function app=runSelene5()
%RUNSELENE5 Live MATLAB Mission Control, with a local replay of every tick.
% Run from the project root. No ROS node starts until Monitor is selected.
setupSelene();
bg=[.037 .061 .094];panel=[.065 .105 .15];fg=[.88 .935 .98];
ice=[.40 .86 .90];gold=[1 .735 .32];muted=[.60 .71 .8];red=[1 .39 .34];
screen=get(groot,'ScreenSize');sz=max([980 620],min([1440 845],screen(3:4)-[60 110]));
fig=uifigure('Name','SELENE 5.0   /   Mission Control','Color',bg,'Visible','off',...
    'Position',[25 45 sz],'CloseRequestFcn',@closeApp);
movegui(fig,'center');
g=uigridlayout(fig,[6 3],'ColumnWidth',{'1.25x','1x',259},...
    'RowHeight',{35,31,'1x',92,34,38},'BackgroundColor',bg,...
    'Padding',[14 9 14 12],'ColumnSpacing',11,'RowSpacing',7);
titleBar=grid(1,1:3,{191,'1x',145,165});
label(titleBar,'SELENE   /   5.0',ice,20);
status=label(titleBar,'MISSION CONTROL',fg,14);
time=label(titleBar,'T +  000.00 s',gold,14);
health=label(titleBar,'ROS 2    OFFLINE',muted,12);
controls=grid(2,1:3,{'1.6x',76,'1x','1x',75,'1x',82,96});
site=pick(controls,{'Connecting Ridge','Shackleton rim','Mons Mouton','Malapert Massif','Synthetic'});
site.ItemsData={'Site01','Site04','Site20','Site23','synthetic'};
tile=uispinner(controls,'Limits',[1 25],'Value',13,'RoundFractionalValues','on',...
    'BackgroundColor',panel,'FontColor',fg,'Tooltip','NASA window or synthetic seed');
scenario=pick(controls,{'nominal','combined','obstacle','slip','drift','wall','loss','battery','blackout'});
plant=pick(controls,{'Six contacts','Light'});plant.ItemsData={'six','light'};
detector=pick(controls,{'rule','tree'});
camera=pick(controls,{'Chase','Overhead','Mast'});
go=button(controls,'Launch',@launch,ice);
stop=button(controls,'STOP',@estop,red);
box=uipanel(g,'BackgroundColor',panel,'BorderType','none');place(box,3,1);
scene=uiaxes(box,'Units','normalized','Position',[0 0 1 1]);
map=uiaxes(g);place(map,3,2);
for ax0=[scene map]
    ax0.Color=panel;ax0.XColor=muted;ax0.YColor=muted;ax0.ZColor=muted;ax0.FontSize=10;
    ax0.Toolbar.Visible='off';ax0.Box='off';
end
stats=uigridlayout(g,[10 1],'RowHeight',{22,'1x','1x','1x',22,'1x','1x','1x','1x','1x'},...
    'Padding',[12 6 7 6],'RowSpacing',1,'BackgroundColor',panel);
place(stats,3,3);label(stats,'01    NAVIGATION',ice,12);
poseText=label(stats,'',fg,12);imu=label(stats,'',fg,12);errorText=label(stats,'',fg,12);
label(stats,'02    DRIVE  /  POWER',ice,12);
wheels=label(stats,'',fg,12);susp=label(stats,'',fg,12);grip=label(stats,'',gold,12);
charge=label(stats,'',fg,12);rangeText=label(stats,'',fg,12);
timeline=uitextarea(g,'Editable','off','BackgroundColor',panel,'FontColor',fg,...
    'FontName','Monospaced','FontSize',12);place(timeline,4,1);
detail=uigridlayout(g,[3 1],'RowHeight',{24,24,24},'RowSpacing',2,'BackgroundColor',panel,'Padding',[10 6 5 4]);
place(detail,4,2);source=label(detail,'',fg,12);
label(detail,'Plan  - - -     Track  ━━    EKF  ○    Scan  ▷',ice,12);
mapNote=label(detail,'',gold,12);
scanView=uiaxes(g);place(scanView,4,3);scanView.Color=panel;scanView.Toolbar.Visible='off';
scanFan=patch(scanView,nan,nan,ice,'EdgeColor',ice,'FaceAlpha',.17);
axis(scanView,[-4.2 4.2 -.1 4.2]);axis(scanView,'off');axis(scanView,'equal');
ops=grid(5,1:3,{'1x','1x',83,'1x','1x',98,85,87});
layer=pick(ops,{'Slope','Elevation','Hazard'});
fault=pick(ops,{'obstacle','slip','battery','gyro','blackout'});
inject=button(ops,'Inject',@injectFault,gold);
button(ops,'Monitor ROS',@monitor,muted);
button(ops,'Reset view',@resetView,muted);
rate=pick(ops,{'1x','2x','5x','10x'});rate.ItemsData=[1 2 5 10];rate.Value=5;
play=button(ops,'Replay',@replay,ice);pauseBtn=button(ops,'Pause',@pauseRun,muted);
track=uislider(g,'Limits',[0 1],'Value',0,'FontColor',muted,'MajorTicks',0:0.2:1,'MinorTicks',[]);
place(track,6,1:3);
for idx0=1:5
    fields={site,tile,scenario,plant,detector};fields{idx0}.ValueChangedFcn=@reset;
end
layer.ValueChangedFcn=@overlay;camera.ValueChangedFcn=@refresh;
track.ValueChangingFcn=@seek;track.ValueChangedFcn=@seek;
running=false;playing=false;paused=false;closing=false;pending='';bridge=[];
q=[];m=[];c=[];last=[];drawRover=[];lines2=[];lines3=[];mapImage=[];state='';events={};
trail=[];lastRender=[];startClock=[];pauseClock=[];pausedTime=0;testMode=false;angle=(-15:15)*pi/30;
reset();fig.Visible='on';drawnow;
if nargout
    app=struct('figure',fig,'run',@testDrive,'seek',@showIndex,'site',site,'tile',tile,...
        'scenario',scenario,'camera',camera,'layer',layer,'plant',plant,'reset',@reset,...
        'launchButton',go,'stopButton',stop,'injectButton',inject,'pauseButton',pauseBtn,...
        'replayButton',play,'fault',fault,'rate',rate,'refresh',@refresh,'stop',@estop,'overlay',@overlay,'track',track,'status',status);
end

    function bar=grid(r,cols,width)
        bar=uigridlayout(g,[1 numel(width)],'ColumnWidth',width,'BackgroundColor',bg,...
            'Padding',[0 0 0 0],'ColumnSpacing',7);place(bar,r,cols);
    end
    function reset(varargin)
        if running || playing,return;end
        if strcmp(site.Value,'synthetic')
            tile.Limits=[1 1e6];
        else
            tile.Value=min(tile.Value,25);tile.Limits=[1 25];
        end
        c=selene5Config(site.Value,tile.Value,scenario.Value,detector.Value,plant.Value);
        if strcmp(c.site,'synthetic')
            m=variableTerrain(c);m.hazard=2*double(m.blocked);m.slopeDeg=atand(m.slope);
            source.Text=sprintf('Synthetic terrain   /   seed %d',c.tile);
        else
            m=v5.lunarTerrain(c);
            source.Text=sprintf('LOLA   /   %s · %02d   /   5 m source',c.site,c.tile);
        end
        q=[];pending='';state='';events={'MISSION TIMELINE     /     ready'};timeline.Value=events;
        track.Limits=[0 c.deadline];track.Value=0;track.MajorTicks=0:30:c.deadline;
        status.Text='READY   /   Select Launch';time.Text='T +  000.00 s';
        trail=m.start;last=[];cla(scene,'reset');cla(map,'reset');
        scene.Color=panel;scene.Toolbar.Visible='off';scene.Projection='perspective';
        scene.Clipping='on';scene.ClippingStyle='rectangle';
        surf(scene,m.X,m.Y,m.z,'FaceColor','interp','EdgeColor',[.47 .54 .6],...
            'EdgeAlpha',.52,'CData',m.z,'FaceLighting','gouraud');
        colormap(scene,[linspace(.30,.82,80)' linspace(.32,.83,80)' linspace(.35,.84,80)']);
        hold(scene,'on');axis(scene,'equal');axis(scene,'off');
        zlim(scene,[min(m.z(:))-1 max(m.z(:))+2]);xlim(scene,[0 36]);ylim(scene,[0 24]);
        light(scene,'Position',[-.45 .65 .8],'Style','infinite');
        h=m.hazard>=2;plot3(scene,m.X(h),m.Y(h),m.z(h)+.015,'s','Color',red,'MarkerSize',4);
        drawRover=v5.artist(scene);
        mapImage=imagesc(map,[0 36],[0 24],m.slopeDeg);hold(map,'on');map.YDir='normal';
        map.Color=panel;map.Toolbar.Visible='off';map.XColor=muted;map.YColor=muted;
        axis(map,'equal');resetView();xlabel(map,'Grid x  /  m');ylabel(map,'Grid y  /  m');
        plot(map,m.start(1),m.start(2),'s','MarkerFaceColor',ice,'Color',ice);
        plot(map,m.goal(1),m.goal(2),'p','MarkerSize',13,'MarkerFaceColor',gold,'Color',gold);
        lines2=gobjects(5,1);lines3=lines2;
        colors={gold,ice,fg,red,ice};styles={'--','-','o','s',':'};
        for j=1:5
            lines2(j)=plot(map,nan,nan,styles{j},'Color',colors{j},'LineWidth',1.8);
            lines3(j)=plot3(scene,nan,nan,nan,styles{j},'Color',colors{j},'LineWidth',1.4);
        end
        overlay();b=preview([m.start 0]);drawRover([m.start 0],b,camera.Value);
        for obj={poseText,imu,errorText,wheels,susp,grip,charge,rangeText},obj{1}.Text='—';end
        set(scanFan,'XData',nan,'YData',nan);buttons();
    end
    function b=preview(s)
        x=[.4 0 -.4 .4 0 -.4];y=[.29 .29 .29 -.29 -.29 -.29];
        H=interp2(m.z,s(1)+1+cos(s(3))*x-sin(s(3))*y,s(2)+1+sin(s(3))*x+cos(s(3))*y);
        b=struct('height',H,'z',mean(H)+.34,'roll',0,'pitch',0,'theta',zeros(1,6),'steer',zeros(1,6));
    end
    function overlay(varargin)
        switch layer.Value
            case 'Slope'
                A=m.slopeDeg;cm=parula(128);txt='SURFACE GRADE   /   degrees';
            case 'Elevation'
                A=m.z;cm=parula(128);txt='ELEVATION   /   m';
            otherwise
                A=double(m.hazard);cm=[.10 .25 .29;.72 .52 .19;.75 .20 .20;.50 .39 .62;.14 .18 .23];
                txt='HAZARDS   /   amber caution · red excluded';
        end
        mapImage.CData=A;colormap(map,cm);
        if strcmp(layer.Value,'Hazard')
            clim(map,[-.5 4.5]);mapNote.Text='Purple unknown    /    grey boundary';
        else
            v=[min(A(:)) max(A(:))];clim(map,[v(1) max(v(2),v(1)+.01)]);
            mapNote.Text=sprintf('Blue   %.2f      →      yellow   %.2f',v(1),v(2));
        end
        title(map,txt,'Color',fg,'FontSize',11);
    end
    function resetView(varargin)
        xlim(map,[-.5 36.5]);ylim(map,[-.5 24.5]);
    end
    function result=testDrive()
        testMode=true;launch();testMode=false;result=q;
    end
    function launch(varargin)
        if running || playing,return;end
        reset();running=true;paused=false;buttons();pending='';pausedTime=0;startClock=tic;lastRender=tic;
        clean=onCleanup(@finish);
        local=c;local.poll=@poll;local.onFrame=@live;
        q=runMission(local);q.config.onFrame=[];q.config.poll=[];
        if closing,return;end
        if ~isempty(q.frames)
            track.Value=0;track.Limits=[0 max(q.t(end),.05)];track.MajorTicks=linspace(0,q.t(end),6);
            showIndex(numel(q.frames));
        end
        status.Text=[upper(q.summary.outcome) '   /   ' q.summary.reason];
        addEvent(sprintf('%6.2f   %s   %s',q.summary.time,q.summary.outcome,q.summary.reason));
    end
    function finish()
        running=false;playing=false;paused=false;
        if closing
            if isvalid(fig),delete(fig);end
        elseif isvalid(fig)
            buttons();
        end
    end
    function buttons()
        busy=running||playing;
        for obj={site,tile,scenario,plant,detector,go},obj{1}.Enable=~busy;end
        play.Enable=~busy && ~isempty(q) && ~isempty(q.frames);
        track.Enable=play.Enable;inject.Enable=running;stop.Enable=busy;
        pauseBtn.Enable=busy;pauseBtn.Text='Pause';
    end
    function action=poll()
        if ~testMode
            drawnow limitrate
            while paused && ~closing,pause(.03);end
        end
        action=pending;pending='';
        if closing,action='stop';end
    end
    function live(f)
        if closing,return;end
        trail(end+1,:)=f.state(1:2);
        if ~strcmp(state,[f.mode f.reason])
            state=[f.mode f.reason];addEvent(sprintf('%6.2f   %s   %s',f.t,f.mode,f.reason));
        end
        if testMode,return;end
        if toc(lastRender)>.067 || f.t<=.05
            render(f,trail);drawnow limitrate;lastRender=tic;
        end
        remaining=f.t/rate.Value-(toc(startClock)-pausedTime);
        if remaining>0 && isempty(pending),pause(min(.2,remaining));end
    end
    function seek(~,event)
        if ~running && ~playing && ~isempty(q)
            showIndex(max(1,min(numel(q.frames),round(event.Value/c.dt))));
        end
    end
    function showIndex(i)
        f=q.frames{i};events={'MISSION TIMELINE    /    recorded'};
        for e=q.events
            if e.time>f.t,break;end
            events{end+1}=sprintf('%6.2f   %s   %s',e.time,e.mode,e.reason);
        end
        timeline.Value=events(max(1,end-3):end);render(f,[m.start;q.truth(1:i,1:2)]);
    end
    function replay(varargin)
        if running || playing || isempty(q) || isempty(q.frames),return;end
        playing=true;buttons();clean=onCleanup(@finish);
        i=max(1,round(track.Value/c.dt));if i>=numel(q.frames),i=1;end
        while playing && ~closing
            if paused,pause(.03);continue;end
            tick=tic;showIndex(i);drawnow;
            if i>=numel(q.frames),break;end
            pause(max(.01,.067-toc(tick)));
            i=min(numel(q.frames),i+max(1,round(toc(tick)*rate.Value/c.dt)));
        end
    end
    function pauseRun(varargin)
        paused=~paused;
        if paused
            pauseClock=tic;pauseBtn.Text='Resume';
        else
            pausedTime=pausedTime+toc(pauseClock);pauseBtn.Text='Pause';
        end
    end
    function estop(varargin)
        pending='stop';paused=false;playing=false;
        if running,addEvent('Operator stop requested');end
    end
    function injectFault(varargin)
        if ~strcmp(pending,'stop'),pending=fault.Value;addEvent(['Injected   /   ' pending]);end
    end
    function addEvent(txt)
        if ~isempty(events) && strcmpi(strtrim(events{end}),strtrim(txt)),return;end
        events{end+1}=txt;timeline.Value=events(max(1,end-3):end);
    end
    function monitor(varargin)
        try
            if isempty(bridge),bridge=v5.rosBridge(42);end
            updateHealth();
        catch err
            health.Text='ROS 2    ERROR';addEvent(err.message);
        end
    end
    function updateHealth()
        if isempty(bridge),return;end
        h=bridge.read();
        if h.supervisorAlive,health.Text='ROS 2    SUPERVISOR OK';
        else,health.Text='ROS 2    NO HEARTBEAT';end
    end
    function refresh(varargin)
        if isempty(last),drawRover([m.start 0],preview([m.start 0]),camera.Value);
        else,drawRover(last.state,last.body,camera.Value);end
    end
    function render(f,xy)
        s=f.state;z=f.obs;b=f.body;
        if isempty(b)
            b=preview(s);b.roll=f.tilt(1);b.pitch=f.tilt(2);
            wheels.Text=sprintf('L / R   %+.2f   %+.2f rad/s',s(4:5));
            susp.Text='Light plant   /   rigid preview';
        else
            wheels.Text=sprintf('Wheel rad/s    %.1f   %.1f   %.1f\n                       %.1f   %.1f   %.1f',b.omega);
            susp.Text=sprintf('Rocker   %+.1f°   %+.1f°\nBogie     %+.1f°   %+.1f°',rad2deg([b.rocker b.bogie]));
        end
        f.body=b;last=f;drawRover(s,b,camera.Value);
        th=s(3)+angle;foot=s(1:2)+.18*[cos(s(3)) sin(s(3))];
        rays=[foot;foot+f.scan(:).*[cos(th)' sin(th)'];foot];
        pts={f.route,xy,f.estimated(1:2),f.known,rays};
        for j=1:5
            a=pts{j};if isempty(a),a=[nan nan];end
            set(lines2(j),'XData',a(:,1),'YData',a(:,2));
            heights=interp2(m.z,a(:,1)+1,a(:,2)+1);
            set(lines3(j),'XData',a(:,1),'YData',a(:,2),'ZData',heights+.045);
        end
        set(scanFan,'XData',[0 -sin(angle).*f.scan 0],'YData',[0 cos(angle).*f.scan 0]);
        poseText.Text=sprintf('EKF   x %.2f   y %.2f  m\nYaw   %+.1f°',f.estimated(1:2),rad2deg(f.estimated(3)));
        imu.Text=sprintf('Pitch   %+.1f°    Roll   %+.1f°\nIMU   %+.2f m/s²   %+.2f rad/s',rad2deg(f.tilt([2 1])),z(4),z(3));
        errorText.Text=sprintf('Major σ   %.3f m    Scan   %.2f m',f.sigma,min(f.scan));
        grip.Text='Slip alert    CLEAR';if f.slip,grip.Text='Slip alert    ACTIVE';end
        if strcmp(c.plant,'light')
            f.body=[];p=v5.slipProbability(f);
            if isfinite(p),grip.Text=sprintf('%s    %.2f%% synth.',grip.Text,100*p);end
        end
        used=max(0,c.startWh-z(9));dist=sum(vecnorm(diff(xy),2,2));
        charge.Text=sprintf('Battery   %.1f%%    −%.3f Wh',100*z(9)/c.capacity,used);
        rangeText.Text='Range    collecting data';
        if dist>.8 && used>.002
            rangeText.Text=sprintf('Est. range   %.1f m   /   10%% reserve',max(0,z(9)-.1*c.capacity)*dist/used);
        end
        prefix='LIVE';if ~running,prefix='REPLAY';end
        status.Text=[prefix '   /   ' upper(f.mode) '   /   ' f.reason];
        time.Text=sprintf('T +  %06.2f s',f.t);track.Value=min(track.Limits(2),f.t);updateHealth();
    end
    function closeApp(varargin)
        closing=true;bridge=[];estop();if ~running && ~playing && isvalid(fig),delete(fig);end
    end
end

function place(h,row,col)
h.Layout.Row=row;h.Layout.Column=unique([col(1) col(end)]);
end
function obj=label(p,txt,color,size)
obj=uilabel(p,'Text',txt,'FontColor',color,'FontSize',size,'FontWeight','bold');
end
function obj=pick(p,items)
obj=uidropdown(p,'Items',items,'BackgroundColor',[.085 .145 .20],'FontColor',[.9 .95 .99]);
end
function obj=button(p,txt,fun,color)
obj=uibutton(p,'Text',txt,'ButtonPushedFcn',fun,'BackgroundColor',color,...
    'FontColor',[.04 .07 .11],'FontWeight','bold','Interruptible','on','BusyAction','queue');
end
