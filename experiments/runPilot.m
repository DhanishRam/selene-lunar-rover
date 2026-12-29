function T=runPilot()
base=campaignFolder('pilot');
[~,first]=runCampaign('pilot',4);
[T,rest]=runCampaign('pilot');
[~,again]=runCampaign('pilot');
assert(height(T)==10 && again.new==0 && again.skipped==10);
if first.new>0
    assert(first.new==4 && rest.skipped==4 && rest.new==6);
    writetable(struct2table([first;rest;again]),fullfile(base,'timing.csv'));
end
q=runMission(seleneConfig(901,'nominal','C',1));
q2=runMission(q.config);assert(isequaln(q,q2),'Pilot not repeatable');
disp([first rest again]);disp(T(:,{'key','outcome','time','gap','residual','charge'}));
end
