function c=selene4Config(seed,condition,detector,terrain)
%SELENE4CONFIG Keep the v3 simulation and detector fixed. Change navigation.
if nargin<1,seed=6111;end
if nargin<2,condition='combined';end
if nargin<3,detector='rule';end
if nargin<4,terrain='varied';end
c=selene3Config(seed,condition,detector,terrain);
c.revision='SELENE-4.0.0';c.v4=true;
if ~isfield(c,'turnLimit'),c.turnLimit=1.5;end
end
