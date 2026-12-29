function [T,R,stats]=generateReport(phase)
% Reconstruct all tables from individual checkpoints and replay final sensors.
setupSelene();if nargin==0,phase=2;end
folder=campaignFolder(sprintf('v%d',phase));if ~isfolder(folder),mkdir(folder);end
T=[auditSplit("development");auditSplit("validation");auditSplit("final")];
assert(height(T)==3000 && numel(unique(T.seed))==40);
F=T(T.split=="final",:);
R=compareEstimates(F);stats=table;disp(R);
writetable(R,fullfile(folder,'estimation.csv'));
if phase==2
    E=auditSplit("extension"); [pairs,stats]=pairResults(E);disp(stats);
    writetable(pairs,fullfile(folder,'pairs.csv'));writetable(stats,fullfile(folder,'pairedSummary.csv'));
    T=[T;E];assert(height(T)==3400&&numel(unique(T.seed))==48);
end
assert(numel(unique(T.key))==height(T));writetable(T,fullfile(folder,'allRuns.csv'));
G=summarizeOutcomes(T,{'split','policy'});disp(G);
writetable(G,fullfile(folder,'outcomes.csv'));
writetable(summarizeOutcomes(T,{'split','policy','condition'}),fullfile(folder,'conditions.csv'));
writetable(summarizeOutcomes(T,{'split','policy','map'}),fullfile(folder,'maps.csv'));
writetable(summarizeOutcomes(T,{'split','map','condition','policy'}),fullfile(folder,'mapConditions.csv'));
writetable(T(T.outcome~="success",:),fullfile(folder,'failures.csv'));
referenceRoutes(fullfile(folder,'reference.png'));
f=showTerrain(seededTerrain(seleneConfig()),'off');exportgraphics(f,fullfile(folder,'terrain.png'),'Resolution',145);close(f);
makePlots(F,R,folder);
end
function makePlots(F,R,folder)
fig=figure('Visible','off','Color','w','Position',[20 20 1220 540]);cleanup=onCleanup(@()close(fig));
tiledlayout(fig,1,2,'Padding','compact','TileSpacing','compact');ax=nexttile;
cols=[.19 .31 .44;.05 .56 .57;.96 .51 .22];
all=zeros(5,3);
conditions=["nominal","slip","loss","obstacle","combined"];
for i=1:5
    for j=1:3
        subset=F.condition==conditions(i)&F.policy==string(char(64+j));
        all(i,j)=sum(F.outcome(subset)=="success");
    end
end
h=bar(ax,all,'EdgeColor','none');
for j=1:3,h(j).FaceColor=cols(j,:);end
xticklabels({'Nominal','Slip','Fix loss','Blockage','Combined'});ylim([0 44]);grid on
ylabel('Arrivals out of 40');title('Completion by condition');
legend('A   Wheels','B   Filter','C   Recovery','Location','southoutside','Orientation','horizontal');
ax=nexttile;
v=F(F.policy=="C",:);
scatter(ax,sqrt(v.wheelMSE),sqrt(v.filterMSE),29,cols(2,:),'filled','MarkerFaceAlpha',.65);
xlabel('Wheel RMSE (m)');ylabel('Filter RMSE (m)');grid on
title(sprintf('Position error fell %.1f%%  /  200 paired traces',R.reductionPercent))
sgtitle('SELENE    /    Eight held-out maps','FontWeight','bold');
exportgraphics(fig,fullfile(folder,'performance.png'),'Resolution',145);
end
