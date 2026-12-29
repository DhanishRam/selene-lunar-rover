function m=lunarSurvey(z)
%LUNARSURVEY Process a south-first 11-by-13 native LOLA height patch in m.
% Terrain gradients and roughness use the source pixel spacing. A second
% interpolation places them on the legacy planner's metre-spaced lattice.
validateattributes(z,{'numeric'},{'size',[11,13],'real'});
z=double(z);
% Symmetric least-squares plane over each native 3x3 neighbourhood.
meanZ=conv2(z,ones(3)/9,'valid');
gx=conv2(z,repmat([1 0 -1],3,1)/30,'valid');
gy=conv2(z,repmat([1;0;-1],1,3)/30,'valid');
sse=zeros(size(meanZ));
for i=-1:1
    for j=-1:1
        residual=z((2:10)+i,(2:12)+j)-meanZ-5*j*gx-5*i*gy;
        sse=sse+residual.^2;
    end
end
[X,Y]=meshgrid(0:36,0:24);
% Bilinear weights are explicit so any unknown corner excludes the cell,
% including at exact grid nodes. No imputed height becomes traversable.
u=(X-18+25)/5; v=(Y-12+20)/5;
dx=u-floor(u);dy=v-floor(v);
k=sub2ind([9 11],floor(v)+1,floor(u)+1);
sample=@(a) (1-dy).*((1-dx).*a(k)+dx.*a(k+9))+dy.*((1-dx).*a(k+1)+dx.*a(k+10));
m.z=sample(z(2:10,2:12));
gx=sample(gx);gy=sample(gy);m.roughness=sample(sqrt(sse/9));
m.missing=~isfinite(m.z+gx+gy+m.roughness);
m.z(m.missing)=0;gx(m.missing)=0;gy(m.missing)=0;m.roughness(m.missing)=0;
m.slope=hypot(gx,gy);m.slopeDeg=atand(m.slope);
m.normals=cat(3,-gx,-gy,ones(size(X)))./sqrt(1+m.slope.^2);
m.hazard=zeros(size(X),'uint8');
m.hazard(m.slopeDeg>=8 | m.roughness>=.4)=1;
m.hazard(m.slopeDeg>=15 | m.roughness>=1)=2;
m.hazard(m.missing)=3;
m.hazard(X==0 | Y==0 | X==36 | Y==24)=4;
m.blocked=m.hazard>=2;
near=conv2(double(m.blocked),ones(3),'same')>0;
m.penalty=1.5*m.slope+.7*m.roughness+3*near;
m.traversability=double(~m.blocked)./(1+m.penalty);
m.X=X;m.Y=Y;m.rocks=false(size(X));m.start=[2 12];m.goal=[34 12];
m.native=z;m.resolution=5;m.spacing=1;
end
