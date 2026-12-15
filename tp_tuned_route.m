function [point,heading,transit]=tp_tuned_route(mode,color,step,margin)
[point,heading,transit]=tp_fast_route(mode,color,step);
if mode==13 || mode==14
    centers=[28 -31;23 -57;7 -42];
    radial=deg2rad([145 140 12]);
    theta=radial(color);
    point=centers(color,:).'+5*[cos(theta);sin(theta)];
    heading=atan2(-sin(theta),-cos(theta));
    if transit,point=[18.7;-17];end
elseif mode==16 && step==1
    point=[4;-24];
elseif mode==18
    corridor=[-10.1 -25;-15.9 -26;-16.25 -39;-36.8 -39; ...
        -36.8 -49;-17.5 -49;-17.5 -59;-36.8 -59;-36.8 -66.8; ...
        -39 -67.5;-39 -74];
    if nargin>=4 && margin
        corridor(9,:)=corridor(10,:);
    end
    point=corridor(step,:).';
end
end
