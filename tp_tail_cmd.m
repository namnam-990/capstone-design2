function cmd=tp_tail_cmd(nav,mode,color,step,range,sensorOK)
% Generate position and body-velocity commands for the existing controller.
pos=nav(1:2);
psi=nav(3);
c=cos(psi); s=sin(psi);
toBody=[c s;-s c];
if mode==15
    centres=[28 -31;23 -57;7 -42];
    direction=[1 1 -1];
    origin=centres(color,:).';
    radial=pos-origin;
    rho=max(hypot(radial(1),radial(2)),0.1);
    normal=radial/rho;
    tangent=direction(color)*[-normal(2);normal(1)];
    velocity=0.76*tangent-min(max(0.48*(rho-5),-0.45),0.45)*normal;
    target=origin+5*normal;
    heading=atan2(velocity(2),velocity(1));
    body=toBody*velocity;
else
    [target,heading,limit]=tp_tail_route(mode,color,step);
    body=min(max(0.48*toBody*(target-pos),-limit),limit);
    if mode==18 && step>=3
        if sensorOK
            clearance=min(max((range-3.0)/1.4,0),1);
            if body(1)>0, body(1)=body(1)*clearance(1);end
            if body(2)>0, body(2)=body(2)*clearance(2);end
            if body(2)<0, body(2)=body(2)*clearance(3);end
        else
            body(:)=0;
        end
    end
end
cmd=[target;heading;body];
end
