function ranges=scan(pose,points,noise)
%SCAN Body-mounted fan of rays against circular survey exclusions and panels.
angles=pose(3)+(-15:15)*pi/30;
xy=points-(pose(1:2)+.18*[cos(pose(3)) sin(pose(3))]);
d2=sum(xy.^2,2);visible=d2<4.42^2;
ranges=4*ones(1,31);
if any(visible)
    a=xy(visible,:)*[cos(angles);sin(angles)];
    disc=.41^2-d2(visible)+a.^2;
    r=a-sqrt(max(0,disc));r(disc<0 | a<0)=inf;
    ranges=min(ranges,min(r,[],1));
end
ranges=max(.04,min(4,ranges+.008*noise));
end
