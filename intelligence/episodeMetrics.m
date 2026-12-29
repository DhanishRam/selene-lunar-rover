function scores=episodeMetrics(y,pred,n,dt)
% Evaluate contiguous high-slip windows within a single mission at a time.
total=0;missed=0;falseStarts=0;delay=0;offset=0;
for k=1:numel(n)
    ix=offset+(1:n(k));offset=offset+n(k);
    label=logical(y(ix)); alert=logical(pred(ix));
    start=find(diff([false;label])>0); stop=find(diff([label;false])<0);
    total=total+numel(start); eligible=false(n(k),1);
    for j=1:numel(start)
        last=min(n(k),stop(j)+round(.5/dt));
        if j<numel(start),last=min(last,start(j+1)-1);end
        range=start(j):last;eligible(range)=true;
        first=find(alert(range),1);
        if isempty(first),missed=missed+1;else,delay=delay+(first-1)*dt;end
    end
    falseStarts=falseStarts+sum(diff([false;alert])>0&~eligible);
end
assert(offset==numel(y)&&numel(pred)==offset);
minutes=dt*offset/60;
scores=table(total,missed,falseStarts,minutes,falseStarts/minutes,delay/(total-missed),...
    'VariableNames',{'episodes','missed','falseStarts','minutes','alarmsPerMin','delaySeconds'});
end
