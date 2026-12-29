function [model,reference]=fit(X,Y,limit)
% Fit with native Statistics toolbox. Export only portable numerical nodes.
names=v3.names();
t=fitctree(X,double(Y),'PredictorNames',names,'MaxNumSplits',limit,...
    'MinLeafSize',30,'Prune','off','Surrogate','off');
[~,idx]=ismember(t.CutPredictor,names); labels=string(t.NodeClass);
assert(all(ismember(labels,["0","1"])));
model=struct('version',3,'names',{names},'column',idx(:),'cut',t.CutPoint,...
    'children',t.Children(:,1),'label',labels=="1");
assert(v3.valid(model));
reference=logical(predict(t,X));assert(isequal(treePredict(model,X),reference));
end
