function s = roverInitial(pose)
%ROVERINITIAL Initial state for the MATLAB reduced contact solver.
% [x y yaw u v yawRate ax ay Wh spin(6) angle(6) steer(6) stop parked]
if nargin==0,pose=[2 12 0];end
validateattributes(pose,{'numeric'},{'real','finite','numel',3});
s=zeros(1,29);s(1:3)=reshape(pose,1,3);s(9)=.75;
end
