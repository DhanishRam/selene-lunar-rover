function [m,hid]=seededTerrain(c)
% A surveyed crossing with a shallow central plain and two crater fields.
s=RandStream('mt19937ar','Seed',c.seed);
[X,Y]=meshgrid(0:36,0:24); y0=randi(s,[10 14]); d=abs(Y-y0);
z=.063*randn(s,size(X));
for k=1:13
    r=1.3+3.3*rand(s); a=36*rand(s); b=24*rand(s);
    rho=hypot(X-a,Y-b)/r;
    z=z+r*(.12*exp(-((rho-1)/.22).^2)-.38*max(0,1-rho.^2));
end
relief=max(max(0,abs(X-21)-6)/5,max(0,d-5)/5);
z=z.*min(1,d/5).*min(1,.13+.58*relief)+.08*sin(X/6);
[gx,gy]=gradient(z); slope=hypot(gx,gy);
rock=rand(s,size(X))<.11;
% Keep an approach and two possible bypasses clear on every generated map.
clearway=d<=1 | (X>=13 & X<=29 & d<=7);
rock(clearway)=false;
m.blocked=rock|slope>=c.slopeLimit|X==0|X==36|Y==0|Y==24;
m.X=X; m.Y=Y; m.z=z; m.slope=slope; m.rocks=rock; m.seed=c.seed;
m.penalty=.9*slope+.15*rand(s,size(X))+.07*d;
m.start=[2 y0]; m.goal=[34 y0];
m.landmarks=[(1:5:36)' 1.5+2*rand(s,8,1);(1:5:36)' 20+2*rand(s,8,1)];
hid.traction=.004+.023*rand(s,size(X))+.02*min(slope,1);
hid.patch=[7+rand(s) 12+rand(s)]; hid.severity=.32+.13*rand(s);
hid.panel=[22*ones(9,1) (y0-4:y0+4)'];
hid.wall=[22*ones(25,1) (0:24)'];
end
