function f=showTerrain(m,visible)
if nargin<2,visible='on';end
f=figure('Color','w','Visible',visible,'Position',[50 50 1200 485]);
tiledlayout(f,1,2,'Padding','compact');
ax=nexttile; imagesc(ax,0:36,0:24,m.penalty);axis xy equal tight;hold on
p=obstacles(m); scatter(p(:,1),p(:,2),19,[.1 .12 .19],'filled')
scatter(m.landmarks(:,1),m.landmarks(:,2),40,'w','^','filled')
title('Traversal penalty and obstacles');xlabel('East (m)');ylabel('North (m)')
colormap(ax,parula); colorbar
ax=nexttile; surf(ax,m.X,m.Y,m.z,m.penalty,'EdgeAlpha',.09);hold on
scatter3(p(:,1),p(:,2),m.z(m.blocked)+.08,18,[.1 .12 .19],'filled')
view(-32,38);title(sprintf('Elevation  /  Seed %d',m.seed))
xlabel('East (m)');ylabel('North (m)');zlabel('Height (m)');colorbar
end
