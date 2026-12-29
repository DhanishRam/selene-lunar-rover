function [x,P,ok,nis]=correctFix(x,P,z,point)
ok=false;nis=inf;
if isempty(point)
    H=[eye(2) zeros(2)];e=z-x(1:2); R=.06^2*eye(2);
else
    [prediction,H]=landmarkPrediction(x,point);
    if isempty(H),return;end
    e=z-prediction;e(2)=mod(e(2)+pi,2*pi)-pi; R=diag([.046^2 .0055^2]);
end
S=H*P*H'+R; nis=e'*(S\e);
if ~isfinite(nis)||nis>16,return;end
K=(P*H')/S; x=x+K*e; x(3)=mod(x(3)+pi,2*pi)-pi;
A=eye(4)-K*H; P=A*P*A'+K*R*K'; P=(P+P')*.5; ok=true;
end
