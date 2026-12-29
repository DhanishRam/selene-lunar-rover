function R=summarizeOutcomes(T,groups)
[g,R]=findgroups(T(:,groups));
R.assigned=splitapply(@numel,T.key,g);
names=["success","abort","timeout","collision","offTarget"];
for s=names
    R.(s)=splitapply(@sum,double(T.outcome==s),g);
end
R.unsafeRestarts=splitapply(@sum,T.restarts,g);
R.minGap=splitapply(@min,T.gap,g);
assert(all(sum(R{:,names},2)==R.assigned),'Outcomes do not reconcile');
end
