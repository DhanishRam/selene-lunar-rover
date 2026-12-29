function folder=campaignFolder(name)
root=fileparts(fileparts(mfilename('fullpath')));
folder=fullfile(root,'results',char(name));
end
