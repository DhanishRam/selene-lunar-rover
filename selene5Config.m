function c=selene5Config(site,tile,condition,detector,plant)
%SELENE5CONFIG SI units. NASA sites use 1 m interpolation of the 5 m product.
% For repeatable synthetic maps, select 'synthetic' and pass the seed as tile.
if nargin<1,site='Site01';end
if nargin<2,tile=13;end
if nargin<3,condition='nominal';end
if nargin<4,detector='rule';end
if nargin<5,plant='light';end
names={'Site01','Site04','Site20','Site23','synthetic'};
site=validatestring(site,names);validateattributes(tile,{'numeric'},{'scalar','integer','positive'});
seed=tile;
if ~strcmp(site,'synthetic')
    assert(tile<=25,'SELENE:window','Use a window number from 1 to 25.');
    seed=9000+100*find(strcmp(site,names))+tile;
end
c=selene4Config(seed,condition,detector,'varied');
c.site=site;c.tile=tile;c.revision='SELENE-5.0-dev';c.v5=true;
c.plant=validatestring(plant,{'light','six'});
c.gradeAware=true;c.v3.fixDelay=.1;c.onFrame=[];c.poll=[];
if strcmp(c.plant,'six')
    c.speed=.48;c.brakeAccel=5;c.deadline=210;
end
end
