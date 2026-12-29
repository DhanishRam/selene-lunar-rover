function y=treePredict(model,X)
% Portable binary tree. Predictor order is frozen in featureNames().
node=ones(size(X,1),1); active=find(model.column(node)>0);
while ~isempty(active)
    ids=node(active); val=X(sub2ind(size(X),active,model.column(ids)));
    right=val>=model.cut(ids);
    node(active)=model.children(ids)+right;
    active=active(model.column(node(active))>0);
end
y=model.label(node); y=y(:);
end
