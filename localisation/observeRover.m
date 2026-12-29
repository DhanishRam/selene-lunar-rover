function z=observeRover(s,acc,bias,clearance,fixAllowed,L,noise,c)
% Simulated sensor bus. Distances in m, speeds in m/s, angles in rad.
rim=s(4:5)*c.radius;
z=[rim+.0025*noise(1:2) bias+.002*noise(3) acc+.035*noise(4) 0 nan nan ...
    min(8,max(0,clearance+.005*max(-3,min(3,noise(5))))) s(6)];
if fixAllowed
    % Cycle among three nearby beacons to avoid sustained radial ambiguity.
    d=(L(:,1)-s(1)).^2+(L(:,2)-s(2)).^2;
    [~,ids]=mink(d,3); j=ids(1+mod(floor(abs(noise(8))*4),3));
    if d(j)<=21^2 && d(j)>.01
        dx=L(j,1)-s(1);dy=L(j,2)-s(2);
        z(5:7)=[j sqrt(d(j))+.046*noise(6) mod(atan2(dy,dx)-s(3)+.0055*noise(7)+pi,2*pi)-pi];
    end
end
end
