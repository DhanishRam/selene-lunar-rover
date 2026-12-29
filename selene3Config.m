function c=selene3Config(seed,condition,detector,terrain)
% Create a version 3 configuration. Use 'rule' or 'tree' for detection.
if nargin<1,seed=901;end
if nargin<2,condition='combined';end
if nargin<3,detector='rule';end
if nargin<4,terrain='classic';end
root=fileparts(mfilename('fullpath'));
if exist('seleneConfig','file')~=2,setupSelene();end
c=seleneConfig(seed,condition,'C',1);c.revision='SELENE-3.0.0';
c.detector=validatestring(detector,{'rule','tree'});
c.v3=struct('terrain',validatestring(terrain,{'classic','varied'}),...
    'wheelRatio',.968,'fixDelay',0,'blackout',[],'gyroDrift',0);
if strcmp(c.v3.terrain,'varied')
    c.capacity=.75;c.startWh=c.capacity;c.deadline=165;c.maxReplans=24;
    c.turnLimit=.30; % Bound encoder yaw during turns on uncertain footing.
end
if strcmp(c.detector,'tree')
    c.onsetGuard=true;
    file=fullfile(root,'models','selene-v3.mat');
    if isfile(file)
        try
            s=load(file,'model');
        catch err
            warning('SELENE:modelRead','Using fixed rule. %s',err.message);
            return
        end
        if isfield(s,'model') && v3.valid(s.model),c.model=s.model;end
    end
end
end
