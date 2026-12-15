function [target,heading,uMax,vMax] = tp_dock_target(mode,bay,cfg)
% Shared commands and Stateflow arrival references, in NED.
e=0;
if bay>=1 && bay<=3, e=cfg(10+bay); end
target=[cfg(4);0];
heading=0;
uMax=0.78; vMax=0.65;
switch mode
    case 5
        target=[cfg(1);cfg(2)];
    case 6
        target=[cfg(3);cfg(2)];
    case 8
        target=[cfg(6);e];
        uMax=0.60;
    case 9
        target=[cfg(6);e];
        heading=cfg(9);
        uMax=0.23; vMax=0.30;
    case {10,11}
        target=[cfg(7);e];
        heading=cfg(9);
        uMax=0.15; vMax=0.62;
    case 12
        target=[cfg(8);e];
        heading=cfg(9);
        uMax=0.15; vMax=0.62;
end
end
