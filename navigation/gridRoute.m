function [xy,cost,expanded]=gridRoute(blocked,price,start,goal,astar)
% Four-connected Dijkstra or A*. Stable tie break by linear index.
[h,w]=size(blocked); n=h*w;
assert(isequal(size(price),[h w]) && all(isfinite(price(:))&price(:)>=1));
a=sub2ind([h w],start(2)+1,start(1)+1);
b=sub2ind([h w],goal(2)+1,goal(1)+1);
xy=zeros(0,2); cost=inf; expanded=0;
if blocked(a)||blocked(b),return;end
[x,y]=meshgrid(0:w-1,0:h-1);
lower=astar*(abs(x-goal(1))+abs(y-goal(2)));
d=inf(n,1); d(a)=0; q=d; q(a)=lower(a); pred=zeros(n,1);
while true
    [best,u]=min(q);
    if isinf(best),return;end
    expanded=expanded+1;
    if u==b, break;end
    q(u)=inf;
    v=u+[h -h 1 -1];
    v=v([x(u)<w-1,x(u)>0,y(u)<h-1,y(u)>0]);
    for k=1:numel(v)
        j=v(k); alt=d(u)+price(j);
        if ~blocked(j) && alt<d(j)
            pred(j)=u; d(j)=alt; q(j)=alt+lower(j);
        end
    end
end
path=b;
while path(1)~=a, path=[pred(path(1));path]; end %#ok<AGROW>
xy=[reshape(x(path),[],1) reshape(y(path),[],1)]; cost=d(b);
end
