function ready=tp_fast_ready(nav,mode,color,step)
[point,heading,transit]=tp_fast_route(mode,color,step);
distance=norm(nav(1:2)-point);
speed=hypot(nav(4),nav(5));
headingError=atan2(sin(nav(3)-heading),cos(nav(3)-heading));
if transit
    ready=distance<0.9;
elseif mode==18 && step<11
    ready=distance<0.72 && speed<0.48 && abs(headingError)<0.14;
else
    ready=distance<0.5 && speed<0.22 && abs(headingError)<0.14;
end
ready=ready && nav(7)>0.5;
end
