function R=compareEstimates(T)
T=T(T.policy=="C"&T.split=="final",:);
assert(height(T)==200,'Missing final C runs');
mses=nan(200,2);
for i=1:height(T)
    f=fullfile(campaignFolder('final'),'records',T.key(i)+".mat");a=load(f,'payload');
    q=a.payload.trace;
    [e,w]=replayEstimates(q.map,q.obs,q.config);
    assert(size(e,1)==T.ticks(i)&&isequaln(e,q.ekf)&&isequaln(w,q.wheel),'Replay failed %s',T.key(i));
    xy=q.truth(:,1:2);
    mses(i,:)=[mean(sum((w(:,1:2)-xy).^2,2)) mean(sum((e(:,1:2)-xy).^2,2))];
end
assert(max(abs(mses-[T.wheelMSE T.filterMSE]),[],'all')<1e-9);
wheel=equalRMSE(mses(:,1));filter=equalRMSE(mses(:,2));reduction=nan;
if wheel>0,reduction=100*(1-filter/wheel);end
R=table(height(T),sum(T.ticks),sum(T.time),wheel,filter,reduction,...
    'VariableNames',{'missions','ticks','seconds','wheelRMSE','filterRMSE','reductionPercent'});
end
