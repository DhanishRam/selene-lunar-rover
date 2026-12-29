function runV4Tests(includeUI)
%RUNV4TESTS Check the incremental planner, estimator, safety and regressions.
if nargin==0,includeUI=true;end
setupSelene();
checkEnergy4();
checkEstimate4();
checkNavigation4();
if includeUI,checkConsole4();end
fprintf('V4 navigation, timestamp, clearance and recovery checks passed. UI included: %d.\n',includeUI);
end
