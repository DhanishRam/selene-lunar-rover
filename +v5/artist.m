function draw = artist(ax)
%ARTIST Draw only from six-wheel simulation telemetry, in the local DEM frame.
% Renderer geometry is a schematic. Wheels use measured per-axle offsets.
hold(ax,'on');
chassis=hgtransform('Parent',ax);
gold=[.98 .65 .19];ivory=[.79 .84 .86];dark=[.12 .18 .24];
boxPart(chassis,[0 0 0],[.66 .46 .17],gold);
boxPart(chassis,[0 0 .102],[.69 .48 .04],ivory);
for i=1:5
    boxPart(chassis,[-.33+.095*i 0 .127],[.088 .427 .014],[.09 .22 .40]);
end
boxPart(chassis,[.256 0 .26],[.04 .04 .32],ivory);
boxPart(chassis,[.256 0 .43],[.114 .25 .088],gold);
for sideCam=[-1 1]
    boxPart(chassis,[.316 sideCam*.08 .43],[.018 .055 .055],dark);
end
for j=1:6
    hub(j)=hgtransform('Parent',ax); %#ok<AGROW>
    [x,y,z]=cylinder(.14,24);
    surface('Parent',hub(j),'XData',x,'YData',(z-.5)*.095,'ZData',y,...
        'FaceColor',[.07 .095 .12],'EdgeColor',[.29 .34 .39],'LineWidth',.75);
    for side=[-.049 .049]
        patch('Parent',hub(j),'XData',x(1,:),'YData',side+0*x(1,:),'ZData',y(1,:),...
            'FaceColor',dark,'EdgeColor',ivory);
        for spoke=(0:4)*2*pi/5
            line('Parent',hub(j),'XData',[0 .12*cos(spoke)],'YData',[side side]*1.02,...
                'ZData',[0 .12*sin(spoke)],'Color',gold,'LineWidth',1.6);
        end
    end
end
for j=1:2
    strut(j)=plot3(ax,nan,nan,nan,'-o','LineWidth',4,'Color',ivory,...
        'MarkerSize',4,'MarkerFaceColor',gold); %#ok<AGROW>
end
draw=@update;
    function update(s,b,cam)
        yaw=s(3);a=cos(yaw);d=sin(yaw);R=[a -d;d a];
        centres=R*[.4 0 -.4 .4 0 -.4;.29 .29 .29 -.29 -.29 -.29]+s(1:2)';
        centres(3,:)=b.height+.14;
        chassis.Matrix=makehgtform('translate',[s(1:2) b.z],'zrotate',yaw,...
            'yrotate',-b.pitch,'xrotate',b.roll);
        for k=1:6
            hub(k).Matrix=makehgtform('translate',centres(:,k)',...
                'zrotate',yaw+b.steer(k),'yrotate',b.theta(k));
        end
        for k=1:2
            t=centres(:,3*k-2:3*k);p=t(:,2);p(3)=p(3)+.20;
            r=mean(t(:,2:3),2);r(3)=r(3)+.10;
            u=[t(:,1) p r t(:,2) r t(:,3)];
            set(strut(k),'XData',u(1,:),'YData',u(2,:),'ZData',u(3,:));
        end
        center=[s(1:2) b.z];dir=[a d 0];right=[d -a 0];
        switch char(cam)
            case 'Overhead'
                eye=center+[0 0 10];target=center;up=[0 1 0];angle=47;
            case 'Mast'
                eye=center+.34*dir+[0 0 .48];target=eye+dir*3+[0 0 -.6];up=[0 0 1];angle=62;
            otherwise
                eye=center-1.85*dir+1.34*right+[0 0 1.18];target=center+.22*dir;up=[0 0 1];angle=42;
        end
        set(ax,'CameraPosition',eye,'CameraTarget',target,'CameraUpVector',up,'CameraViewAngle',angle);
    end
end

function boxPart(parent,o,s,color)
v=dec2bin(0:7)-'0';
faces=[1 2 4 3;5 7 8 6;1 5 6 2;3 4 8 7;2 6 8 4;1 3 7 5];
patch('Parent',parent,'Vertices',(v-.5).*s+o,'Faces',faces,...
    'FaceColor',color,'EdgeColor',[.15 .19 .23],'LineWidth',.6);
end
