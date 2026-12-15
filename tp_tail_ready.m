function ready=tp_tail_ready(nav,mode,color,step)
[point,heading]=tp_tail_route(mode,color,step);
d=norm(nav(1:2)-point);
speed=hypot(nav(4),nav(5));
e=atan2(sin(nav(3)-heading),cos(nav(3)-heading));
ready=nav(7)>0.5 && d<0.5 && speed<0.22 && abs(e)<0.14;
end
