function ready=tp_tuned_ready(nav,mode,color,step,margin)
if nargin<5,margin=false;end
[point,heading,transit]=tp_tuned_route(mode,color,step,margin);
distance=norm(nav(1:2)-point);
speed=hypot(nav(4),nav(5));
error=atan2(sin(nav(3)-heading),cos(nav(3)-heading));
if transit
    ready=distance<1.15;
elseif mode==18 && step<11
    ready=distance<0.76 && speed<0.54 && abs(error)<0.14;
elseif mode==13
    ready=distance<0.66 && speed<0.36 && abs(error)<0.16;
else
    ready=distance<0.5 && speed<0.22 && abs(error)<0.14;
end
ready=ready && nav(7)>0.5;
end
