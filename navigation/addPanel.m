function m=addPanel(m,panel)
m.blocked(sub2ind(size(m.blocked),panel(:,2)+1,panel(:,1)+1))=true;
mask=false(size(m.blocked));mask(sub2ind(size(mask),panel(:,2)+1,panel(:,1)+1))=true;
m.detourBuffer=conv2(double(mask),ones(3),'same')>0;
end
