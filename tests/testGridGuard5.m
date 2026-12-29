function testGridGuard5()
%TESTGRIDGUARD5 Deterministic boundary checks and replay of two timing traces.
root=setupSelene();u=[.21 .03];
for ms=[0 249.999 250 250.001 253.515 702 Inf nan -1]
    [v,stop]=v5.gridGuard(u,0,true,ms,true,false);
    if ms>=0 && ms<=250,assert(~stop && isequal(v,u));
    else,assert(stop && all(v==0));end
end
for bad={[.701 0],[0 -.81],[nan 0],[0 inf]}
    [v,stop]=v5.gridGuard(bad{1},0,true,5,true,false);
    assert(stop && all(v==0));
end
[v,stop]=v5.gridGuard(u,0,true,5,false,false);assert(stop && all(v==0));
stop=false;
for k=47:54
    [v,stop]=v5.gridGuard(u,k-47,k==47,11,true,stop);
    assert(stop==(k>=52));
    if stop,assert(all(v==0));else,assert(isequal(v,u));end
end
[v,stop]=v5.gridGuard(u,0,true,1,true,stop);assert(stop && all(v==0));
% A counterfactual replay with the logged, later timestamp. No new DDS run.
for entry={'network.csv','network-early.csv','network-repeat.csv'}
    T=readtable(fullfile(root,'documentation','evidence','v5',entry{1}));
    first=find(T.latencyMs>250,1);stop=false;
    for k=1:height(T)
        [v,stop]=v5.gridGuard([T.vCmd(k) T.yawCmd(k)],0,true,T.latencyMs(k),true,stop);
        assert(stop==(~isempty(first) && k>=first));
        if stop,assert(all(v==0));end
    end
end
end
