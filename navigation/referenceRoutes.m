function r=referenceRoutes(plotFile)
m=loadReference(); p=1+3*m.penalty; a=m.start; b=m.goal;
[r.short,r.distance]=gridRoute(m.blocked,ones(size(p)),a,b,true);
r.repriced=sum(p(sub2ind(size(p),r.short(2:end,2)+1,r.short(2:end,1)+1)));
[r.weighted,r.cost]=gridRoute(m.blocked,p,a,b,true);
[~,r.dijkstra]=gridRoute(m.blocked,p,a,b,false);
wall=m.blocked; wall(22:end,33)=true;
[r.detour,r.remaining]=gridRoute(wall,p,[30 40],b,true);
wall(:,33)=true;
[r.none,r.infinity]=gridRoute(wall,p,[30 40],b,true);
r.command=followRoute(r.none,[30 40 0],1);
if nargin==0,return;end
f=figure('Visible','off','Color','white','Position',[50 50 1250 480]); clean=onCleanup(@() close(f));
tiledlayout(f,1,2,'Padding','compact');
for i=1:2
    ax=nexttile; z=m.penalty; z(m.blocked)=nan;
    imagesc(ax,0:60,0:40,z,'AlphaData',~isnan(z)); axis xy equal tight
    set(ax,'Color',[.10 .14 .20]); colormap(ax,flipud(bone(128))); hold on
    if i==1
        plot(r.short(:,1),r.short(:,2),'-','Color',[.86 .25 .08],'LineWidth',2)
        plot(r.weighted(:,1),r.weighted(:,2),'-','Color',[0 .48 .47],'LineWidth',2)
        title(sprintf('Shortest %g m   /   Terrain-aware %g m',r.distance,size(r.weighted,1)-1))
        legend('Shortest','Terrain-aware','Location','southoutside','Orientation','horizontal')
    else
        plot([32 32],[21 40],'-','Color',[.86 .25 .08],'LineWidth',4)
        plot(r.detour(:,1),r.detour(:,2),'-','Color',[0 .48 .47],'LineWidth',2)
        title(sprintf('Detour %g m   /   Entry cost %.3f',size(r.detour,1)-1,r.remaining))
        legend('New wall','Replanned route','Location','southoutside','Orientation','horizontal')
    end
    xlabel('East (m)'); ylabel('North (m)')
end
exportgraphics(f,plotFile,'Resolution',145);
end
