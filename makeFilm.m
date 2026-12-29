function file=makeFilm(phase,preview)
% Render deterministic telemetry, no camera capture or external video tools.
setupSelene();if nargin<1,phase=2;end
if nargin<2,preview=false;end
folder=campaignFolder(sprintf('v%d',phase));if ~isfolder(folder),mkdir(folder);end
file=fullfile(folder,'SELENE.mp4');
fps=15; seconds=[15 20 20 20 15];
if ~preview
    writer=VideoWriter(file,'MPEG-4');writer.FrameRate=fps;writer.Quality=94;open(writer);
end
r=referenceRoutes(); q=runMission(seleneConfig(901,'combined')); w=runMission(seleneConfig(990,'wall'));
for section=1:5
    if preview && section==5 && ~isfile(fullfile(folder,'outcomes.csv')),continue;end
    [image,tracks,colors]=scene(section,r,q,w,phase,folder);
    n=seconds(section)*fps;
    for j=1:numel(tracks)
        a=tracks{j};u=linspace(0,1,size(a,1)); v=linspace(0,1,4*n+1);
        tracks{j}=round(interp1(u,a,v,'linear'));
    end
    for k=1:n
        for j=1:numel(tracks)
            a=tracks{j};
            for ii=(k-1)*4+1:k*4+1
                image=disc(image,a(ii,1),a(ii,2),3,colors(j,:));
            end
        end
        if preview&&k~=round(n*.82),continue;end
        frame=image;
        for j=1:numel(tracks)
            point=tracks{j}(4*k+1,:);
            frame=disc(frame,point(1),point(2),11,[250 250 250]);
            frame=disc(frame,point(1),point(2),7,colors(j,:));
        end
        x=round(60+1160*(sum(seconds(1:section-1))+k/fps)/90);
        frame(679:682,60:x,1)=70;frame(679:682,60:x,2)=220;frame(679:682,60:x,3)=192;
        if preview || k==round(n*.82),imwrite(frame,fullfile(folder,sprintf('scene%d.png',section)));end
        if ~preview,writeVideo(writer,frame);end
    end
    fprintf('Section %d rendered\n',section)
end
if ~preview
    close(writer);v=VideoReader(file);
    assert(abs(v.Duration-90)<.1&&v.Width==1280&&v.Height==720,'Video verification failed');
    disp([v.Duration v.FrameRate v.Width v.Height]);
end
end
function I=disc(I,x,y,r,color)
ix=max(1,x-r):min(size(I,2),x+r);iy=max(1,y-r):min(size(I,1),y+r);
d=(ix-x).^2+(iy'-y).^2<=r*r;
for l=1:3
    region=I(iy,ix,l);region(d)=color(l);I(iy,ix,l)=region;
end
end
function [I,paths,ink]=scene(section,r,q,w,phase,folder)
navy=[11 21 35]/255;white=[235 243 250]/255;gray=[160 184 205]/255;
aqua=[67 227 192]/255;orange=[255 176 77]/255;
fig=figure('Visible','off','Color',navy,'Units','pixels','Position',[5 5 1280 720],...
    'InvertHardcopy','off','PaperPositionMode','auto');cleanup=onCleanup(@()close(fig));
ax=axes(fig,'Position',[0 0 1 1],'XLim',[0 1280],'YLim',[0 720],...
    'YDir','reverse','Visible','off','Color',navy,'NextPlot','add');
label(ax,60,52,'S E L E N E    /    LUNAR ROVER',15,aqua,true);
label(ax,1024,52,sprintf('FLIGHT LOG    %02d / 05',section),13,gray,true);
line(ax,[60 1220],[86 86],'Color',[.22 .30 .39]);line(ax,[60 1220],[680 680],'Color',[.15 .22 .3],'LineWidth',2);
titles={'Why travel farther?','A wall cuts the original route','Wheel spin hides lost ground','When every route is blocked','What the holdout showed'};
label(ax,60,133,titles{section},31,white,true);
paths={}; ink=[orange;aqua]*255;
if section<=4
    if section<=2
        m=loadReference(); span=[60 40];step=10.6;start=m.start;
    else
        m=q.map;if section==4,m=w.map;end
        span=[36 24];step=17.65;start=m.start;
    end
    convert=@(a)[77+a(:,1)*step 627-a(:,2)*step];
    val=min(1,m.penalty/max(m.penalty(:)));
    rgb=cat(3,.16+.36*val,.25+.26*val,.34+.18*val);
    for j=1:3,channel=rgb(:,:,j);channel(m.blocked)=navy(j);rgb(:,:,j)=channel;end
    image(ax,'XData',[77 77+step*span(1)],'YData',[627 627-step*span(2)],'CData',rgb);
    switch section
        case 1
            paths={convert(r.short),convert(r.weighted)};
            notes={'Shortest route',sprintf('%d m     /     %.3f cost',r.distance,r.repriced),...
                'Terrain-aware route',sprintf('%d m     /     %.3f cost',size(r.weighted,1)-1,r.cost),...
                'Both pay the same entry penalty.', 'Dijkstra confirms the lower cost.'};
        case 2
            start=r.detour(1,:);panel=convert([32 21;32 40]);
            line(ax,panel(:,1),panel(:,2),'Color',orange,'LineWidth',6);
            paths={convert(r.detour)};ink=ink(2,:);
            notes={'Observed wall','The upper crossing closes.','Remaining route',sprintf('%d m     /     %.3f cost',size(r.detour,1)-1,r.remaining),...
                'The rover replans from the wall.', 'Only the remaining trip is priced.'};
        case 3
            p=q.plans(end).panel;panel=convert(p);
            line(ax,panel(:,1),panel(:,2),'Color',[.92 .40 .35],'LineWidth',9);
            paths={convert(q.wheel(:,1:2)),convert(q.estimate(:,1:2))};
            notes={'Wheel odometry',sprintf('%.2f m position RMSE',sqrt(q.summary.wheelMSE)),...
                'Fused estimate',sprintf('%.2f m position RMSE',sqrt(q.summary.filterMSE)),...
                'Two fixes confirm recovery.',sprintf('Stop error %.2f m  /  %.0f%% charge',q.summary.distance,100*q.summary.charge)};
        case 4
            p=w.plans(end).panel;panel=convert(p);
            line(ax,panel(:,1),panel(:,2),'Color',orange,'LineWidth',9);
            paths={convert(w.estimate(:,1:2))};ink=ink(2,:);
            notes={'Full-width wall','No feasible crossing','Controlled stop',sprintf('%.2f s     /     %.2f rad/s',w.summary.time,w.summary.residual),...
                'The brake stays latched.',sprintf('%d restarts  /  No contact',w.summary.restarts)};
    end
    p=convert([start;m.goal]);plot(ax,p(:,1),p(:,2),'o','MarkerSize',10,'MarkerFaceColor',white,'MarkerEdgeColor',navy);
    yy=[225 273 355 403 532 575];cc=[orange;white;aqua;white;gray;gray];
    for i=1:6,label(ax,766,yy(i),notes{i},[17+2*(i==2||i==4)],cc(i,:),i<5);end
else
    A=readtable(fullfile(folder,'outcomes.csv'),'TextType','string');A=sortrows(A(A.split=="final",:),'policy');
    E=readtable(fullfile(folder,'estimation.csv'));
    rows={'Wheels','Sensor fusion','Fusion + recovery'};
    label(ax,60,202,'ARRIVALS   /   200 MATCHED SCENARIOS PER METHOD',14,gray,true);
    for j=1:3
        y=260+(j-1)*86; label(ax,60,y,rows{j},18,white,true);
        line(ax,[335 741],[y y],'LineWidth',16,'Color',[.17 .24 .32]);
        line(ax,[335 335+406*A.success(j)/200],[y y],'LineWidth',16,'Color',aqua);
        label(ax,776,y,num2str(A.success(j)),20,white,true);
    end
    label(ax,907,242,'POSITION RMSE',14,gray,true);
    label(ax,904,300,sprintf('%.1f%% lower',E.reductionPercent),26,aqua,true);
    label(ax,907,359,sprintf('%.3f to %.3f m',E.wheelRMSE,E.filterRMSE),18,white,true);
    label(ax,907,404,'200 recovery traces',16,gray,false);
    final=sprintf('%d collisions in 600 final runs    /    Eight synthetic maps',sum(A.collision));
    label(ax,60,535,final,20,white,true);
    if phase==2
        P=readtable(fullfile(folder,'pairedSummary.csv'));
        last=sprintf('ML comparison    /    Both %d     Rules only %d     Tree only %d     Neither %d',P.both,P.ruleOnly,P.treeOnly,P.neither);
    else
        last='Scored independently of the 15 controlled-stop cases.';
    end
    label(ax,60,601,last,17,gray,false);
end
drawnow;
I=print(fig,'-RGBImage','-r0');I=I(round(linspace(1,size(I,1),720)),round(linspace(1,size(I,2),1280)),:);
end
function label(ax,x,y,txt,sz,color,bold)
weight='normal';if bold,weight='bold';end
text(ax,x,y,txt,'FontName','Helvetica','FontUnits','pixels','FontSize',sz*1.28,...
    'FontWeight',weight,'Color',color,'Interpreter','none','Clipping','off');
end
