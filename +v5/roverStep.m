function [s,q] = roverStep(s,Z,demand,dt,mu)
%ROVERSTEP Native six-contact model. No Simscape, external code or toolboxes.
% s = v5.roverInitial([x y yaw]); [s,q] = v5.roverStep(s,Z,[v yawRate]);
% Z is a south-first metre-spaced DEM, or [] for the synthetic bump course.
% q is truth telemetry for logging. Do not pass q to the navigation policy.
if nargin<4,dt=.05;end
if nargin<5,mu=.64;end
validateattributes(s,{'numeric'},{'real','finite','size',[1 29]});
validateattributes(demand,{'numeric'},{'real','finite','numel',2});
validateattributes(dt,{'numeric'},{'positive','scalar','<=',1});
validateattributes(mu,{'numeric'},{'scalar','nonnegative','finite'});
X=[.4 0 -.4 .4 0 -.4];Y=[.29 .29 .29 -.29 -.29 -.29];
R=.14;I=.5*.8*R^2;M=27.2;Iz=2.248721656470588;
n=max(1,ceil(dt/.0025-1e-10));h=dt/n;wh=s(9);
[pose,N,g,margin,H,invalid]=support(s,X,Y,Z);
s(28)=s(28)||invalid;
for k=1:n
    v=demand(1);w=demand(2);
    if s(28),v=0;w=0;end
    omega=s(10:15);steer=s(22:27);
    a=cos(s(3));b=sin(s(3));
    friction=mu*ones(1,6);
    if isempty(Z)
        x=s(1)+a*X-b*Y;friction(x>3.5 & x<4)=.13;
    end
    ratio=hypot(g(1),g(2))/g(3);
    s(29)=v==0 && w==0 && hypot(s(4),s(5))<=.060 && abs(s(6))<=.10 && ...
        margin>0 && all(abs(omega)<=.45) && all(friction>=ratio & N*ratio*R<=.95);
    if s(29)
        s(4:8)=0;s(10:15)=0;s(22:27)=steer+clip(-steer,1.8*h);
        [pose,N,g,margin,H,invalid]=support(s,X,Y,Z);
        s(28)=s(28)||invalid;
        tau=-N*R.*(g(1)*cos(s(22:27))+g(2)*sin(s(22:27)))/g(3);
        slip=zeros(1,6);motor=0;
    else
        tx=v-w*Y;ty=w*X;
        target=mod(atan2(ty,tx)+pi/2,pi)-pi/2;
        steer=steer+clip(clip(target,.75)-steer,1.8*h);
        s(22:27)=steer;c=cos(steer);d=sin(steer);
        reference=clip((tx.*c+ty.*d)/R,8);
        tau=clip(.65*(reference-omega),.95);
        u=s(4);l=s(5);r=s(6);
        vx=u-r*Y;vy=l+r*X;
        along=vx.*c+vy.*d;side=-vx.*d+vy.*c;
        delta=omega*R-along;
        slip=delta./max(.1,max(abs(along),abs(omega*R)));
        speed=hypot(delta,side);
        gain=friction.*N.*tanh(speed/.075)./max(speed,1e-12);
        drive=gain.*delta;corner=-gain.*side;
        drag=.035*N.*tanh(along/.025);
        fx=(drive-drag).*c-corner.*d;fy=(drive-drag).*d+corner.*c;
        next=omega+h*(tau-R*drive)/I;
        avg=.5*(next+omega);motor=sum(max(0,tau.*avg));
        s(10:15)=next;s(16:21)=s(16:21)+h*avg;
        acceleration=[sum(fx)/M+g(1) sum(fy)/M+g(2)];
        s(7:8)=s(7:8)+(1-exp(-h/.08))*(acceleration-s(7:8));
        s(4:5)=[u l]+h*(acceleration+[r*l -r*u]);
        s(6)=r+h*sum(X.*fy-Y.*fx)/Iz;
        du=h*.5*(s(4)+u)*cos(pose(3));dl=h*.5*(s(5)+l)*cos(pose(2));
        angle=h*.5*(s(6)+r);
        a=cos(s(3)+.5*angle);b=sin(s(3)+.5*angle);
        s(1:3)=s(1:3)+[a*du-b*dl b*du+a*dl angle];
        [pose,N,g,margin,H,invalid]=support(s,X,Y,Z);
        s(28)=s(28)||invalid;
    end
    s(9)=max(0,s(9)-h*(8+motor/.78)/3600);s(28)=s(28)||s(9)<=0;
end
q=struct('x',s(1),'y',s(2),'yaw',s(3),'speed',s(4),'side',s(5),'yawRate',s(6), ...
    'wh',s(9),'power',3600*(wh-s(9))/dt,'omega',s(10:15),'theta',s(16:21), ...
    'steer',s(22:27),'stop',logical(s(28)),'parked',logical(s(29)), ...
    'z',pose(1),'roll',pose(2),'pitch',pose(3),'rocker',pose(4:5), ...
    'bogie',pose(6:7),'margin',margin,'height',H,'normal',N,'slip',slip,'torque',tau);
end

function y=clip(x,m)
y=max(-m,min(m,x));
end

function [pose,N,g,margin,H,invalid]=support(s,X,Y,Z)
a=cos(s(3));b=sin(s(3));
x=s(1)+a*X-b*Y;y=s(2)+b*X+a*Y;
if isempty(Z)
    H=.075*exp(-((x-1.52)/.29).^2-((y-.29)/.33).^2) ...
        +.095*exp(-((x-2.9)/.45).^2-((y+.29)/.37).^2) ...
        +.048*exp(-((x-4.27)/.35).^2);
else
    [ny,nx]=size(Z);
    assert(nx>=2 && ny>=2 && all(x>=0 & x<=nx-1 & y>=0 & y<=ny-1), ...
        'SELENE:wheelBoundary','Wheel outside terrain.');
    i=min(floor(x),nx-2);j=min(floor(y),ny-2);
    u=x-i;v=y-j;k=1+j+ny*i;
    H=(1-v).*((1-u).*Z(k)+u.*Z(k+ny))+v.*((1-u).*Z(k+1)+u.*Z(k+ny+1));
    assert(all(isfinite(H)),'SELENE:wheelMissing','Missing height below wheel.');
end
f=H([1 4]);m=H([2 5]);r=H([3 6]);
rock=atan((f-.5*(m+r))/.6);pitch=mean(rock);
roll=atan((sum(H(1:3))-sum(H(4:6)))/(3*.58));
pose=[.34+mean(H) roll pitch rock-pitch atan((m-r)/.4)-rock];
g=[-tan(pitch) -tan(roll) 1];g=1.62*g/norm(g);
p=[-.0014705882352941168 0]+.2831372549019631*(g(1:2)-s(7:8))/g(3);
margin=min([.4 .29]-abs(p));
invalid=margin<=.035 || s(9)<=0 || max(abs(pose(4:7)))>=.55;
shift=clip(p(1)/.4,1);mid=min(1/3,1-abs(shift));
shares=[.5*(1-mid+shift) mid .5*(1-mid-shift)];
side=clip(p(2)/.29,1);
N=27.2*g(3)*[shares*(.5+.5*side) shares*(.5-.5*side)];
end
