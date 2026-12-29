function q=replayRun(key)
% Reproduce an assigned run in memory. The checkpoint is never updated.
for group=["development","validation","final","extension","pilot"]
    f=fullfile(campaignFolder(group),'records',string(key)+".mat");
    if isfile(f)
        d=load(f);q=runMission(d.c);
        assert(isequaln(q.summary,d.summary)&&isequaln(q.events,d.events),'Replay mismatch %s',key);
        if isfield(d.payload,'trace'),assert(isequaln(d.payload.trace,q),'History mismatch %s',key);end
        return;
    end
end
error('SELENE:key','Unknown key %s',key)
end
