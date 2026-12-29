function [totals,passed,R]=evaluateV3(destination,study)
%EVALUATEV3 Run a known regression and the independent v3 comparison.
root=setupSelene();
if nargin<2,study='confirmation';end
study=validatestring(study,{'initial','confirmation'});
if nargin==0||isempty(destination),destination=fullfile(root,'results','v3',study);end
if ~isfolder(destination),mkdir(destination);end
f=load(fullfile(root,'models','selene-v3.mat'),'model','meta');
policies=["rule","legacy","tree"];seeds=5001:5012;candidate="tree";
if strcmp(study,'confirmation')
    policies(end+1)="guarded";seeds=5201:5212;candidate="guarded";
end
assert(v3.valid(f.model)&&isempty(intersect([f.meta.training f.meta.validation],seeds)));
D=v3.evaluate(3001:3012,[.70 .71 .72 .86],"slip",policies,f.model,false);
diagnostic=v3.summarize(D,{'policy','speed'});
disp(diagnostic);writetable(diagnostic,fullfile(destination,'diagnostic.csv'));
R=v3.evaluate(seeds,[.52 .64 .70 .71 .72 .86 .95 1.02],...
    ["nominal","slip","loss","obstacle","combined"],policies,f.model,true);
assert(height(R)==480*numel(policies));
writetable(R,fullfile(destination,'trials.csv'));
totals=v3.summarize(R,{'policy'});speeds=v3.summarize(R,{'policy','speed'});
conditions=v3.summarize(R,{'policy','condition'});
writetable(speeds,fullfile(destination,'speeds.csv'));
writetable(conditions,fullfile(destination,'conditions.csv'));
writetable(totals,fullfile(destination,'totals.csv'));
a=totals(totals.policy==candidate,:);b=totals(totals.policy=="rule",:);
m=speeds(speeds.policy==candidate,:);n=speeds(speeds.policy=="rule",:);
assert(isequal(m.speed,n.speed)&&all(totals.assigned==480));
passed=all(diagnostic.missed(diagnostic.policy==candidate)==0)&&...
    all(m.missed<=n.missed)&&a.falsePerMinute<b.falsePerMinute&&...
    a.collisions+a.restarts+a.fallback==0;
disp(totals);fprintf('Detector criterion passed: %d. Evidence in %s\n',passed,destination);
end
