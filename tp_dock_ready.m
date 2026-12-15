function yes=tp_dock_ready(nav,phase,bay,cfg)
[target,heading]=tp_dock_target(phase,bay,cfg);
d=hypot(nav(1)-target(1),nav(2)-target(2));
speed=hypot(nav(4),nav(5));
a=atan2(sin(nav(3)-heading),cos(nav(3)-heading));
yes=false;
if nav(7)<0.5, return; end
switch phase
    case {5,6}
        yes=d<0.45 && speed<0.28;
    case {7,8}
        yes=d<0.44 && speed<0.17 && abs(a)<0.13;
    case 9
        yes=d<0.42 && speed<0.12 && abs(a)<0.045 && abs(nav(6))<0.04;
    case {10,11,12}
        yes=d<0.52 && speed<0.085 && abs(a)<0.068;
end
end
