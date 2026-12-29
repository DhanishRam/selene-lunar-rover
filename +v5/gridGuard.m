function [demand,latched]=gridGuard(lastCommand,age,received,elapsedMs,frameValid,latched)
%GRIDGUARD One time sample for the deadline check and recorded elapsedMs.
% When publication is deliberately suppressed, elapsedMs covers the
% observation path only. Enforce age from the last received command.
invalid=any(~isfinite(lastCommand)) || abs(lastCommand(1))>.7 || abs(lastCommand(2))>.8;
late=received && (~isfinite(elapsedMs) || elapsedMs<0 || elapsedMs>250 || ~frameValid);
latched=latched || late || invalid || age<0 || age>4 || ~isfinite(age);
demand=lastCommand;
if latched,demand=[0 0];end
end
