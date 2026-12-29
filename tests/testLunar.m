function testLunar()
% Run from the project root with setupSelene(); testLunar();
[X,Y]=meshgrid(-30:5:30,-25:5:25);
A=5+.1*X-.2*Y;
m=v5.lunarSurvey(A);
expected=5+.1*(m.X-18)-.2*(m.Y-12);
assert(max(abs(m.z-expected),[],'all')<1e-11);
assert(max(abs(m.slope-hypot(.1,.2)),[],'all')<1e-11);
assert(max(abs(m.roughness),[],'all')<1e-11);
assert(max(abs(sum(m.normals.^2,3)-1),[],'all')<1e-11);
assert(isequal(m.hazard(2:end-1,2:end-1),ones(23,35,'uint8')));
A(6,7)=nan;m=v5.lunarSurvey(A);
assert(m.missing(13,19) && all(m.blocked(m.missing)) && all(isfinite(m.z(:))));
m=v5.lunarSurvey(.4*X);
assert(all(m.blocked(:)));
[m,h]=v5.lunarTerrain();
assert(nnz(m.nativeSpotCount)==17 && abs(median(m.nativeRMSHeight(:))-.2892221510410309)<1e-10);
assert(isequal(m.centerXY,[-10997.5 -12002.5]));
assert(max(abs(m.centerLatLon-[-89.46315775697248 -137.50198490762307]))<1e-10);
assert(m.z(13,19)==1944.76708984375 && abs(m.z(8,16)-1944.69716796875)<1e-10);
assert(abs(m.slopeDeg(13,19)-4.390245163954117)<1e-10);
assert(abs(m.roughness(13,19)-.1057644902669533)<1e-10);
assert(abs(m.penalty(8,16)-.18474615124518884)<1e-10);
assert(~any(m.rocks(:)) && all(h.traction(:)>=0) && all(h.traction(:)<1));
for site=["Site01","Site04","Site20","Site23"]
    for tile=1:25
        m=v5.lunarTerrain(struct('site',site,'tile',tile));
        assert(isequal(size(m.z),[25 37]) && all(isfinite(m.z(:))));
        assert(all(m.blocked(m.missing)) && all(m.traversability(m.blocked)==0));
    end
end
fprintf('Lunar terrain checks passed including 100 native windows.\n');
end
