function [point,heading,transit]=tp_fast_route(mode,color,step)
[point,heading]=tp_tail_route(mode,color,step);
transit=mode==13 && color==1 && step==1 || mode==16 && step==1;
if mode==16 && step==1
    point=[6;-23];
end
end
