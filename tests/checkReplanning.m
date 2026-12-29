function checkReplanning()
%CHECKREPLANNING Standalone checks for the v3 reference-grid comparison.
t = comparePlanners(1);
d = t(t.planner=="D* Lite",:);
assert(height(t)==21 && height(d)==7);
assert(isequal(d.reachable,logical([1;1;1;1;0;1;1])));
assert(isequaln(d.steps,[96;48;72;74;NaN;72;72]));
assert(isequal(round(d.cost,3),[108.045;54.108;114.942;118.688;inf;114.942;114.942]));
assert(isequal(d.changedCells,[0;0;11;1;9;10;0]));
assert(all(d.expanded([2 7])==0) && all(d.expanded([1 3:6])>0));

% Entry costs are asymmetric. The start has no charge, the goal does.
blocked = false(3,5);
price = ones(size(blocked));
price(2,[1 5]) = [99 3];
a = [0 1]; b = [4 1];
[path,c,~,s] = dstarLite(blocked,price,a,b);
assert(c==6 && isequal(path,[(0:4)' ones(5,1)]));
[~,reverse] = dstarLite(blocked,price,b,a);
assert(reverse==102);
price(2,3) = 20;
[detour,c,~,s] = dstarLite(blocked,price,a,b,s);
assert(c==8 && ~ismember([2 1],detour,'rows'));
price(2,3) = 1;
[restored,c,~,s] = dstarLite(blocked,price,a,b,s);
assert(c==6 && isequal(restored,path));
[same,~,n,reused] = dstarLite(blocked,price,a,b,s);
assert(n==0 && isequal(same,path) && isequal(reused,s));

% Both endpoints can become blocked and recover without losing the cache.
for col = [1 5]
    blocked(2,col) = true;
    [none,c,~,s] = dstarLite(blocked,price,a,b,s);
    assert(isequal(size(none),[0 2]) && c==inf);
    blocked(2,col) = false;
    [again,c,~,s] = dstarLite(blocked,price,a,b,s);
    assert(c==6 && isequal(again,path));
end
[atGoal,c,~,s] = dstarLite(blocked,price,b,b,s);
assert(c==0 && isequal(atGoal,b) && s.km==4);
[single,c] = dstarLite(false,1,[0 0],[0 0]);
assert(c==0 && isequal(single,[0 0]));

% Adding 15 to 1.001 in one operation rounds above adding 1 fifteen times.
% A repair of the last edge must still propagate back to the start.
corridor = false(1,17);
price = ones(size(corridor));
price(end) = 1.001;
[~,~,~,s] = dstarLite(corridor,price,[0 0],[16 0]);
price(end) = 2;
[~,c,n] = dstarLite(corridor,price,[0 0],[16 0],s);
assert(c==17 && n>0);

% Move off the old route and change costs and occupancy together. A private
% stream keeps the trial reproducible without touching mission randomness.
stream = RandStream('mt19937ar','Seed',3701);
blocked = rand(stream,9,13)<.18;
price = 1+rand(stream,9,13);
goal = [12 8];
blocked(end) = false;
s = [];
for k = 1:60
    start = [randi(stream,13)-1 randi(stream,9)-1];
    edited = randi(stream,numel(price)-1,1,3);
    blocked(edited) = ~blocked(edited);
    blocked(start(2)+1,start(1)+1) = false;
    price(edited) = 1+3*rand(stream,1,3);
    [p,c,~,s] = dstarLite(blocked,price,start,goal,s);
    [~,optimum] = gridRoute(blocked,price,start,goal,false);
    assert(c==optimum || abs(c-optimum)<1e-9);
    if isinf(optimum)
        assert(isempty(p));
    else
        assert(isequal(p(1,:),start) && isequal(p(end,:),goal));
        idx = sub2ind(size(price),p(:,2)+1,p(:,1)+1);
        assert(all(sum(abs(diff(p,1,1)),2)==1) && ~any(blocked(idx)));
        assert(abs(sum(price(idx(2:end)))-c)<1e-9);
    end
end
end
