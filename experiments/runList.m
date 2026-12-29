function M=runList(group)
% Whole-map split. Noise keyed by map and repetition, never by policy.
switch char(group)
    case 'development', maps=1:24;
    case 'validation', maps=25:32;
    case 'final', maps=33:40;
    case 'extension', maps=41:48;
    case 'pilot', maps=0;
    otherwise,error('SELENE:group','Unknown split');
end
conds=["nominal","slip","loss","obstacle","combined"];
methods=["A","B","C"]; reps=5; phase=1; version="SELENE-1.0.0";
if strcmp(group,'extension'),methods=["rule","tree"];phase=2;version="SELENE-2.0.0";end
if strcmp(group,'pilot'),methods="C";reps=2;phase=0;end
[mm,r,d,g]=ndgrid(1:numel(methods),1:reps,1:5,maps);
map=g(:);rep=r(:);condition=reshape(conds(d(:)),[],1);policy=reshape(methods(mm(:)),[],1);
seed=1100+map*37;
if phase==0,seed=900+5*(rep-1)+d(:);end
noise=seed*100+rep; split=repmat(string(group),size(map));version=repmat(version,size(map));
pair=compose("P%d-M%02d-F%d-R%d",repmat(phase,size(map)),map,d(:),rep);
key=pair+"-"+policy;
M=table(key,pair,split,map,seed,noise,condition,rep,policy,version);
assert(numel(unique(M.key))==height(M));
end
