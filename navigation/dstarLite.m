function [xy,cost,expanded,state] = dstarLite(blocked,price,start,goal,state)
%DSTARLITE Repair a four-neighbour route to a fixed goal after map changes.
% Pass the fourth output back as the fifth input, or omit it for a fresh
% search. Coordinates are zero-based [x y]. A step pays the destination's
% price. As in gridRoute, prices are at least one for the Manhattan bound.
[h,w] = size(blocked);
n = h*w;
assert(ismatrix(blocked) && all(blocked(:)==0 | blocked(:)==1), ...
    'SELENE:grid','Expected a binary obstacle map');
assert(isequal(size(price),[h w]) && isreal(price) && all(isfinite(price(:)) & price(:)>=1), ...
    'SELENE:cost','Expected a finite entry price of at least one for every cell');
assert(isequal(size(start),[1 2]) && isequal(size(goal),[1 2]), ...
    'SELENE:endpoint','Expected a start and goal in [x y] coordinates');
points = double([start;goal]);
assert(all(points>=0 & points<[w h] & points==fix(points),'all'), ...
    'SELENE:endpoint','Start or goal outside the grid');
start = points(1,:); goal = points(2,:);
a = 1 + start(2) + h*start(1);
b = 1 + goal(2) + h*goal(1);
blocked = logical(blocked);
price = double(price);
enter = price(:);
enter(blocked) = inf;
ids = (1:n)';
x = floor((ids-1)/h);
y = mod(ids-1,h);
distance = abs(x-start(1)) + abs(y-start(2));

if nargin<5 || isempty(state)
    % Geometric neighbours are also predecessors, even when their directed
    % edge weights differ. Keep them in linear-index order to break ties.
    adj = ids + [-h -1 1 h];
    adj([x==0 y==0 y==h-1 x==w-1]) = 0;
    km = 0;
    g = inf(n,1);
    rhs = g;
    % Indexed priority queue. One row per cell, [Inf Inf] means absent.
    % Linear minimum scans keep this implementation simple on small grids.
    queue = inf(n,2);
    updateVertex(b);
else
    assert(isequal(size(state.blocked),[h w]) && isequal(state.goal,goal), ...
        'SELENE:plannerState','Start a fresh search after changing grid size or goal');
    adj = state.adj;
    km = state.km + sum(abs(start-state.start));
    g = state.g;
    rhs = state.rhs;
    queue = state.queue;
    changed = find(state.blocked(:)~=blocked(:) | state.price(:)~=price(:));
    % An occupancy change affects both incident directions. A price change
    % affects predecessors because the changed cell is the destination.
    affected = unique([changed;reshape(adj(changed,:),[],1)]);
    for v = reshape(affected(affected~=0),1,[])
        updateVertex(v);
    end
end

expanded = 0;
while true
    first = min(queue(:,1));
    if isinf(first), break; end
    % Process ties at the start bound conservatively. Summing a suffix
    % with a Manhattan distance can round above repeated unit additions
    % on the same route. Allow one rounding unit per cell in a simple path.
    bound = g(a)+km;
    if g(a)==rhs(a) && isfinite(bound) && first>bound+n*eps(bound), break; end
    ties = find(queue(:,1)==first);
    [second,pos] = min(queue(ties,2));
    u = ties(pos);
    old = [first second];
    current = key(u);
    if less(old,current)
        % Moving the start leaves lower bounds in the queue. Refresh lazily.
        queue(u,:) = current;
        continue
    end
    expanded = expanded+1;
    queue(u,:) = inf;
    if g(u)>rhs(u)
        g(u) = rhs(u);
    else
        g(u) = inf;
        updateVertex(u);
    end
    for v = adj(u,adj(u,:)~=0)
        updateVertex(v);
    end
end

state = struct('blocked',blocked,'price',price,'start',start,'goal',goal, ...
    'adj',adj,'km',km,'g',g,'rhs',rhs,'queue',queue);
cost = g(a);
xy = zeros(0,2);
if isinf(cost), return; end
path = zeros(n,1);
path(1) = a;
count = 1;
while path(count)~=b
    [~,next] = bestSuccessor(path(count));
    assert(g(next)<g(path(count)),'SELENE:plannerState','Route failed to descend');
    count = count+1;
    path(count) = next;
end
path = path(1:count);
xy = [x(path) y(path)];

    function k = key(cellId)
        value = min(g(cellId),rhs(cellId));
        k = [value+distance(cellId)+km value];
    end

    function [value,successor] = bestSuccessor(cellId)
        neighbours = adj(cellId,adj(cellId,:)~=0);
        [value,index] = min(enter(neighbours)+g(neighbours));
        successor = neighbours(index);
    end

    function updateVertex(cellId)
        if blocked(cellId)
            rhs(cellId) = inf;
        elseif cellId==b
            rhs(cellId) = 0;
        else
            rhs(cellId) = bestSuccessor(cellId);
        end
        if g(cellId)==rhs(cellId)
            queue(cellId,:) = inf;
        else
            queue(cellId,:) = key(cellId);
        end
    end
end

function tf = less(left,right)
tf = left(1)<right(1) || (left(1)==right(1) && left(2)<right(2));
end
