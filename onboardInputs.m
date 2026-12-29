function [c,m]=onboardInputs(c,m)
% Only fixed settings, inference parameters and the surveyed map go onboard.
% New fields stay simulator-side until explicitly included here.
settings={'dt','radius','track','maxWheel','wheelAccel','brakeAccel',...
    'idleW','turnW','slipW','capacity','method','detector','model',...
    'speed','turnLimit','onsetGuard','reserve','stopWh','body','rock','margin','lookout','startWh','controlPeriod',...
    'lostSlow','lostStop','maxWait','maxReplans','entry','exit','alertHold','labelThreshold'};
survey={'blocked','X','Y','z','penalty','start','goal','landmarks'};
if isfield(c,'v5') && c.v5
    settings=[settings {'gradeAware'}];
    survey=[survey {'slope','riskPenalty'}];
end
c=rmfield(c,setdiff(fieldnames(c),settings));
m=rmfield(m,setdiff(fieldnames(m),survey));
if isfield(c,'model') && isstruct(c.model)
    inference={'version','names','column','cut','children','label'};
    c.model=rmfield(c.model,setdiff(fieldnames(c.model),inference));
end
end
