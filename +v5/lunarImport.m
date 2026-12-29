function file=lunarImport(site,folder)
%LUNARIMPORT Download and independently verify a pinned NASA elevation GeoTIFF.
% Original data stays in results/lunar/original. This only reads local samples.
root=fileparts(fileparts(mfilename('fullpath')));
if nargin<1,site='Site01';end
if nargin<2,folder=fullfile(root,'results','lunar','original');end
site=char(site);
assert(ismember(string(site),["Site01","Site04","Site20","Site23"]), ...
    'SELENE:lunarSite','Unknown PGDA site.');
base=fullfile(root,'data','lunar',site);
meta=jsondecode(fileread([base '.json']));
name=[site '_final_adj_5mpp_surf.tif'];
url=['https://pgda.gsfc.nasa.gov/data/LOLA_5mpp/' site '/' name];
assert(strcmp(url,meta.source_url),'SELENE:lunarSource','Unexpected download URL.');
if ~isfolder(folder),mkdir(folder);end
file=fullfile(folder,name);
if ~isfile(file)
    part=[tempname(folder) '.tif'];
    guard=onCleanup(@()discard(part));
    websave(part,url,weboptions('Timeout',180,'ContentType','binary'));
    verifySource(part,meta);
    movefile(part,file);
    clear guard
else
    verifySource(file,meta);
end
% The digest pins the projection and data type. Tiff reads the native values
% independently of the Python strip reader, without a Mapping Toolbox licence.
t=Tiff(file,'r');
closeTiff=onCleanup(@()close(t));
z=read(t);
assert(isa(z,'single') && isequal(size(z),[meta.rows meta.cols]), ...
    'SELENE:lunarFormat','Expected a float32 LDEM raster.');
f=fopen([base '.f32'],'rb','ieee-le');
assert(f>=0,'SELENE:lunarWindow','Missing published windows.');
closeFile=onCleanup(@()fclose(f));
for k=1:25
    cr=meta.center_col_row(k,:)+1;
    expected=fread(f,[13 11],'single=>single')';
    actual=z(cr(2)+(-5:5),cr(1)+(-6:6));
    assert(isequaln(expected,actual),'SELENE:lunarWindow','Crop %d mismatch.',k);
end
assert(isempty(fread(f,1,'uint8')),'SELENE:lunarWindow','Unexpected trailing data.');
fprintf('%s matched the original NASA LDEM and all 25 native windows.\n',site);
end

function verifySource(file,meta)
fid=fopen(file,'rb');
assert(fid>=0,'SELENE:lunarSource','Cannot read the elevation file.');
closeFile=onCleanup(@()fclose(fid));
digest=java.security.MessageDigest.getInstance('SHA-256');
while ~feof(fid)
    bytes=fread(fid,2^20,'*int8');
    if ~isempty(bytes),digest.update(bytes);end
end
sha=lower(reshape(dec2hex(typecast(digest.digest(),'uint8'),2)',1,[]));
assert(strcmp(sha,meta.source_sha256),'SELENE:lunarSource','Source checksum mismatch.');
end

function discard(file)
if isfile(file),delete(file);end
end
