function G=summarize(R,columns)
[group,G]=findgroups(R(:,columns));
total=@(v)splitapply(@sum,double(v),group);
G.assigned=total(ones(height(R),1));
G.arrived=total(R.outcome=="success");G.aborts=total(R.outcome=="abort");
G.timeouts=total(R.outcome=="timeout");G.offTarget=total(R.outcome=="offTarget");
G.collisions=total(R.outcome=="collision");G.restarts=total(R.restarts);G.fallback=total(R.fallback);
G.episodes=total(R.episodes);G.missed=total(R.missed);
G.falseStarts=total(R.falseStarts); G.falsePerMinute=G.falseStarts./total(R.minutes);
delay=R.meanDelay;delay(~isfinite(delay))=0;
G.delaySeconds=total(delay.*(R.episodes-R.missed))./(G.episodes-G.missed);
G.windowRecall=total(R.overlap)./total(R.positiveWindows);
G.closestM=splitapply(@min,R.minGap,group);
assert(all(G.assigned==G.arrived+G.aborts+G.timeouts+G.offTarget+G.collisions));
end
