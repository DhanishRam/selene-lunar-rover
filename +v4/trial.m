function c=trial(version,seed,scenario,detector)
% Paired versions share seed, sensors, detector and physical constraints.
scenario=validatestring(scenario,{'obstacle','combined','delayed'});
condition='obstacle';
if strcmp(scenario,'combined'),condition='combined';end
if version==3
    c=selene3Config(seed,condition,detector,'varied');
else
    assert(version==4);
    c=selene4Config(seed,condition,detector,'varied');
end
if strcmp(scenario,'delayed')
    c.v3.fixDelay=.10;
    c.v3.blackout=[5 12;24 29];
end
end
