function fig=lunarPlot(site,tile)
%LUNARPLOT Show field estimates and the planner's exclusion mask.
if nargin<1,site='Site01';end
if nargin<2,tile=13;end
m=v5.lunarTerrain(struct('site',site,'tile',tile));
fig=figure('Name','SELENE 5 | Lunar survey','Color','w','Position',[80 80 1120 760]);
t=tiledlayout(fig,2,2,'Padding','compact','TileSpacing','compact');
title(t,sprintf('%s / %02d     |     NASA LRO LOLA 5 m model on a 1 m planning grid',site,tile));
layers={m.z,m.slopeDeg,m.roughness,m.hazard};
names={'Surface height (m)','Local slope (degrees)','Detrended RMS roughness (m)','Planning hazards'};
for i=1:4
    ax=nexttile(t);
    v=double(layers{i});
    if i<4,v(m.missing)=nan;end
    imagesc(ax,0:36,0:24,v,'AlphaData',isfinite(v));
    axis(ax,'xy','equal','tight');xlabel(ax,'Grid x (m)');ylabel(ax,'Grid y (m)');
    title(ax,names{i});cb=colorbar(ax);colormap(ax,parula(128));
    if i==4
        colormap(ax,[.73 .92 .86;.97 .78 .34;.84 .25 .18;.44 .32 .6;.08 .16 .22]);
        clim(ax,[-.5 4.5]);cb.Ticks=0:4;
        cb.TickLabels={'Open','Caution','Excluded','Unknown','Boundary'};
        hold(ax,'on');
        plot(ax,m.start(1),m.start(2),'ko','MarkerFaceColor','w');
        plot(ax,m.goal(1),m.goal(2),'ks','MarkerFaceColor','w');
    end
end
end
