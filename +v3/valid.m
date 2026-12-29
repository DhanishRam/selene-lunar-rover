function ok=valid(m)
% Reject unknown schemas, invalid branches, missing leaves and cycles.
ok=false;
if ~isstruct(m)||~isscalar(m)||~all(isfield(m,{'names','version','column','children','cut','label'})),return;end
if ~isequal(m.version,3)||~isequal(m.names,v3.names()),return;end
n=numel(m.column);
if n<3||n>255||~isequal([n 1],size(m.column),size(m.children),size(m.cut),size(m.label)),return;end
if ~isnumeric(m.column)||~isnumeric(m.children)||~isnumeric(m.cut)||~islogical(m.label)||...
        ~isreal(m.column)||~isreal(m.children)||~isreal(m.cut),return;end
b=find(m.column>0);left=m.children(b);edges=sort([left;left+1]);
ok=all(ismember(m.column,0:numel(m.names))) && all(isfinite(m.cut(b))) && ...
    all(left>b) && isequal(edges,(2:n)') && all(m.children(m.column==0)==0);
end
