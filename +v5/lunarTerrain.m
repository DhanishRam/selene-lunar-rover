function [m,hid]=lunarTerrain(c)
%LUNARTERRAIN Load a checksummed crop. The environment and sensor fixtures
% returned in hid are simulation assumptions, never measured lunar hazards.
if nargin<1,c=struct('site','Site01','tile',13,'seed',901);end
site=char(c.site);tile=c.tile;
assert(ismember(string(site),["Site01","Site04","Site20","Site23"]), ...
    'SELENE:lunarSite','Unknown PGDA site.');
validateattributes(tile,{'numeric'},{'scalar','integer','>=',1,'<=',25});
base=fullfile(fileparts(fileparts(mfilename('fullpath'))),'data','lunar',site);
[native,meta]=window(base,tile);
[count,cm]=window([base '-counts'],tile);
[rmsZ,rm]=window([base '-rms'],tile);
assert(isequal(cm.tiepoint,rm.tiepoint,meta.tiepoint) && ...
    isequal(cm.center_col_row,rm.center_col_row,meta.center_col_row), ...
    'SELENE:lunarRegistration','Quality products are not co-registered.');
m=v5.lunarSurvey(native);
m.nativeSpotCount=count;m.nativeRMSHeight=rmsZ;
m.site=site;m.tile=tile;m.source=meta.source_url;
cr=meta.center_col_row(tile,:);
m.centerXY=reshape(meta.tiepoint(4:5),1,2)+[5 -5].*(cr+.5);
x=m.centerXY(1);y=m.centerXY(2);
m.centerLatLon=[2*atand(hypot(x,y)/3474800)-90 atan2d(x,y)];
if ~isfield(c,'seed'),c.seed=901;end
m.seed=c.seed;
% Artificial beacons, slip patches and obstacles for existing fault schedules.
m.landmarks=[(1:5:36)' repmat(2,8,1);(1:5:36)' repmat(22,8,1)];
stream=RandStream('mt19937ar','Seed',c.seed);
hid.traction=min(.30,.004+.023*rand(stream,size(m.X))+.1*m.slope+.025*m.roughness);
hid.patch=[8 13];hid.severity=.35;
hid.panel=[repmat(13,5,1) (10:14)'];
hid.panels={hid.panel,[repmat(25,5,1) (9:13)']};
hid.wall=[repmat(13,25,1) (0:24)'];
end

function [native,meta]=window(base,tile)
meta=jsondecode(fileread([base '.json']));
assert(isequal(meta.scale(:)',[5 5 0]) && ...
    isequal(meta.params(:)',[-90 0 1 0 0 1737400 1737400 0]), ...
    'SELENE:lunarProjection','Unsupported georeferencing.');
fid=fopen([base '.f32'],'rb','ieee-le');
assert(fid>=0,'SELENE:lunarData','Could not open native windows.');
cleanup=onCleanup(@()fclose(fid));
raw=fread(fid,Inf,'*uint8');
assert(numel(raw)==25*11*13*4,'SELENE:lunarData','Truncated crop file.');
digest=java.security.MessageDigest.getInstance('SHA-256');
digest.update(typecast(raw,'int8'));
sha=lower(reshape(dec2hex(typecast(digest.digest(),'uint8'),2)',1,[]));
assert(strcmp(sha,meta.windows_sha256),'SELENE:lunarData','Window checksum mismatch.');
fseek(fid,(tile-1)*11*13*4,'bof');
native=flipud(fread(fid,[13 11],'single=>double')');
end
