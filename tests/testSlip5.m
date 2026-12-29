function testSlip5()
%TESTSLIP5 Verify the display's lookup, fail-closed cases and truth isolation.
root=setupSelene();
m=readtable(fullfile(root,'models','v5','slip-calibration.csv'),'TextType','string');
assert(height(m)==4);
for j=1:height(m)
    f=struct('t',.25,'body',[],'slip',logical(m.alert(j)),'detector',m.detector(j));
    wanted=(m.positive(j)+.5)/(m.windows(j)+1);
    p=v5.slipProbability(f);
    assert(p>0 && p<1 && p==wanted);
    f.state=[Inf NaN -10];f.mode='other';f.reason='unused';f.t=.45;
    f.detector=char(f.detector);
    assert(v5.slipProbability(f)==p);
    f.body=struct('slip',.95);assert(isnan(v5.slipProbability(f)));
    f.body=[];f.t=.2;assert(isnan(v5.slipProbability(f)));
    f.t=.25;f.slip=NaN;assert(isnan(v5.slipProbability(f)));
    f.slip=false;f.detector='unknown';assert(isnan(v5.slipProbability(f)));
end
assert(isnan(v5.slipProbability(struct())));
% This extra synthetic replay is an integration check and never a fit input.
c=selene5Config('synthetic',12201,'slip','tree','light');
without=runMission(c);
c.onFrame=@v5.slipProbability;
withDisplay=runMission(c);
assert(without.summary.ticks>=5 && ~without.summary.fallback);
assert(isequal(withDisplay.commands,without.commands) && isequal(withDisplay.alarm,without.alarm));
assert(isequaln(withDisplay.truth,without.truth));
assert(isnan(v5.slipProbability(withDisplay.frames{1})));
assert(isfinite(v5.slipProbability(withDisplay.frames{5})));
fprintf('Slip display verified for all bins, unsupported frames and unchanged commands.\n');
end
