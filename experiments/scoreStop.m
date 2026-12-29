function outcome=scoreStop(mode,distance,t,charge,stopped,collision,c)
if collision,outcome='collision';
elseif t>c.deadline,outcome='timeout';
elseif strcmp(mode,'abort'),outcome='abort';
elseif strcmp(mode,'arrive') && stopped && distance<=1 && charge>=c.reserve,outcome='success';
elseif strcmp(mode,'arrive'),outcome='offTarget';
else,outcome='timeout';
end
end
