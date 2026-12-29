function results = comparePlanners(repeats)
%COMPAREPLANNERS Compare grid search and incremental repair on SELENE terrain.
% Each stage starts all timed samples from the same map and planner state.
% Only one repaired state advances to the next stage. No files are written.
if nargin==0, repeats = 5; end
validateattributes(repeats,{'double'},{'scalar','integer','positive','finite'});
setupSelene();
m = loadReference();
price = 1+3*m.penalty;
stages = ["Initial";"Moved";"Partial wall";"Extended wall";"Closed wall";"Reopened";"Unchanged"];
starts = [m.start;repmat([30 40],numel(stages)-1,1)];
% Add a wall at x = 32 from the given y through the north boundary.
firstY = [41 41 21 20 0 21 21];
methods = ["Dijkstra";"A*";"D* Lite"];
stage = repelem(stages,numel(methods));
planner = repmat(methods,numel(stages),1);
position = repelem(starts,numel(methods),1);
changedCells = zeros(size(stage));
cost = inf(size(stage));
steps = nan(size(stage));
expanded = zeros(size(stage));
elapsed = zeros(numel(stage),repeats);
state = [];
previous = m.blocked;
row = 0;
for k = 1:numel(stages)
    blocked = m.blocked;
    blocked(firstY(k)+1:end,33) = true;
    start = starts(k,:);
    for j = 1:numel(methods)
        row = row+1;
        changedCells(row) = nnz(blocked~=previous);
        for sample = 0:repeats
            timer = tic;
            if j==3
                [path,c,n,next] = dstarLite(blocked,price,start,m.goal,state);
            else
                [path,c,n] = gridRoute(blocked,price,start,m.goal,j==2);
            end
            ms = 1000*toc(timer);
            if sample==0
                % Discard the first timing, retain the answer for repeat checks.
                checkPath(path,c,blocked,price,start,m.goal);
                if j==1
                    optimum = c;
                else
                    assert(c==optimum || abs(c-optimum)<1e-9, ...
                        'SELENE:plannerCost','%s disagrees with Dijkstra at %s',methods(j),stages(k));
                end
                cost(row) = c;
                expanded(row) = n;
                if ~isempty(path), steps(row) = size(path,1)-1; end
                firstPath = path;
            else
                elapsed(row,sample) = ms;
                assert(isequal(path,firstPath) && c==cost(row) && n==expanded(row), ...
                    'SELENE:plannerRepeat','Nonrepeatable %s result at %s',methods(j),stages(k));
            end
        end
    end
    state = next;
    previous = blocked;
end
results = table(stage,planner,position(:,1),position(:,2),changedCells,isfinite(cost), ...
    steps,cost,expanded,median(elapsed,2),repmat(repeats,size(stage)), ...
    'VariableNames',{'stage','planner','startX','startY','changedCells','reachable', ...
    'steps','cost','expanded','medianMs','samples'});
end

function checkPath(path,cost,blocked,price,start,goal)
if isempty(path)
    assert(cost==inf && isequal(size(path),[0 2]));
    return
end
assert(isequal(path(1,:),start) && isequal(path(end,:),goal));
assert(all(sum(abs(diff(path,1,1)),2)==1));
idx = sub2ind(size(price),path(:,2)+1,path(:,1)+1);
assert(~any(blocked(idx)) && numel(unique(idx))==numel(idx));
assert(abs(cost-sum(price(idx(2:end))))<1e-9);
end
