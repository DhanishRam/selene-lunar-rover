function root = setupSelene()
% Add only source folders. Do not put cached runs or release copies on path.
root = fileparts(mfilename('fullpath'));
folders = {'config','terrain','rover','navigation','localisation','intelligence',...
    'faultRecovery','missionControl','experiments','tests'};
for i=1:numel(folders), addpath(fullfile(root,folders{i})); end
end
