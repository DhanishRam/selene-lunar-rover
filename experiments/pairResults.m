function [pairs,stats]=pairResults(T)
a=sortrows(T(T.policy=="rule",:),'pair'); b=sortrows(T(T.policy=="tree",:),'pair');
assert(height(a)==200 && height(b)==200 && numel(unique(a.pair))==200 && ...
    isequal(a.pair,b.pair)&&isequal(a.noise,b.noise)&&isequal(a.seed,b.seed)&&isequal(a.condition,b.condition));
first=a.outcome=="success";second=b.outcome=="success"; both=first&second;
pairs=a(:,{'pair','map','condition','rep','noise'});
pairs.rule=a.outcome;pairs.tree=b.outcome;
pairs.dt=b.time-a.time;pairs.chargePP=100*(b.charge-a.charge);
pairs.dt(~both)=nan;pairs.chargePP(~both)=nan;
safe=~any(b.restarts>0|b.outcome=="collision"&a.outcome~="collision") && ...
    sum(b.outcome=="collision")<=sum(a.outcome=="collision");
stats=table(sum(both),sum(first&~second),sum(~first&second),sum(~first&~second),...
    mean(a.time(both)),mean(b.time(both)),100*mean(a.charge(both)),100*mean(b.charge(both)),...
    safe&&nnz(second)>nnz(first),'VariableNames',{'both','ruleOnly','treeOnly','neither',...
    'ruleSeconds','treeSeconds','ruleChargePct','treeChargePct','promote'});
assert(sum(stats{1,1:4})==200);
end
