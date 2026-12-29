function p=slipProbability(f)
%SLIPPROBABILITY Display-only synthetic frequency for the latest slip window.
% Inputs are detector identity, its held alert and the measurement timestamp.
% NaN until the first decision and for unsupported plants, packets or models.
p=NaN;
if ~isstruct(f) || ~isscalar(f) || ~all(isfield(f,{'t','slip','detector','body'})) || ...
        ~isempty(f.body) || ~isnumeric(f.t) || ~isreal(f.t) || ~isscalar(f.t) || ...
        ~isfinite(f.t) || f.t<.25 || ~isscalar(f.slip) || ...
        ~(islogical(f.slip)||isnumeric(f.slip)) || ~isreal(f.slip) || ...
        ~(f.slip==0||f.slip==1)
    return
end
if ~(isrow(f.detector)&&ischar(f.detector) || isstring(f.detector)&&isscalar(f.detector))
    return
end
if strcmp(f.detector,'rule'),d=0;
elseif strcmp(f.detector,'tree'),d=1;
else,return
end
persistent rate
if isempty(rate)
    file=fullfile(fileparts(fileparts(mfilename('fullpath'))),'models','v5','slip-calibration.csv');
    if ~isfile(file),return;end
    try
        m=readtable(file,'TextType','string');
        z=[m.alert m.windows m.positive m.maps];
        if ~isequal(size(z),[4 4]) || ~isnumeric(z) || any(~isfinite(z) | z~=fix(z),'all') || ...
                ~isequal(m.detector,["rule";"rule";"tree";"tree"]) || ...
                ~isequal(m.alert,[0;1;0;1]) || any(m.windows<50 | m.positive<0 | ...
                m.positive>m.windows | m.maps<4 | m.maps>12)
            return
        end
        rate=(m.positive+.5)./(m.windows+1);
    catch
        return
    end
end
p=rate(1+2*d+double(f.slip));
end
