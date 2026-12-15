function [point, heading, limit] = tp_tail_route(mode,color,step)
% Course coordinates [north east] in metres. Obstacles are laid out in four rows.
buoys=[28 -31;23 -57;7 -42];
side=[-1 -1 1];
heading=0;
limit=[0.95;0.72];
switch mode
    case {13,14}
        point=buoys(color,:).'+[5*side(color);0];
        heading=(side(color)>0)*pi;
        if mode==13 && color==1 && step==1
            point=[18.7;-18];
        end
    case 16
        points=[12 -21;-10.1 -20];
        point=points(step,:).';
    case 17
        point=[-10.1;-20];
        limit=[0.6;0.45];
    otherwise
        % Cross the entrances on their centre lines and shift north/south
        % in the middle of each 10 m gap between floating barriers.
        points=[-10.1 -25;-15.9 -26;-15.9 -39;-38.5 -39; ...
            -38.5 -49;-15.9 -49;-15.9 -59;-38.5 -59;-38.5 -66.5; ...
            -39 -67;-39 -74];
        point=points(step,:).';
        heading=-pi/2;
        limit=[1.0;0.8];
end
end
