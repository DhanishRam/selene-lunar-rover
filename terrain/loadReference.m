function m=loadReference(t)
if nargin==0
    t=readtable(fullfile(fileparts(fileparts(mfilename('fullpath'))),'data','SELENE-terrain.csv'));
end
assert(isequal(t.Properties.VariableNames,{'x_m','y_m','blocked','terrain_penalty'}),'SELENE:schema','Wrong grid schema');
assert(height(t)==2501,'SELENE:size','Expected 2501 grid rows');
assert(all(ismember(t.x_m,0:60)&ismember(t.y_m,0:40)&ismember(t.blocked,[0 1])),'SELENE:grid','Invalid grid value');
assert(all(t.terrain_penalty>=0 & isfinite(t.terrain_penalty)),'SELENE:cost','Invalid terrain penalty');
ix=sub2ind([41,61],t.y_m+1,t.x_m+1);
assert(numel(unique(ix))==2501,'SELENE:duplicate','Duplicate cell');
m.blocked=false(41,61); m.penalty=zeros(41,61);
m.blocked(ix)=logical(t.blocked); m.penalty(ix)=t.terrain_penalty;
m.start=[2 20]; m.goal=[58 20];
assert(~any(m.blocked(21,[3 59])),'SELENE:endpoint','Start or goal is blocked');
end
