function cmd=tp_fast_cmd(nav,mode,color,step,range,sensorOK)
if mode==14 || mode==17
    cmd=tp_tail_cmd(nav,mode,color,step,range,sensorOK);
    return
end
psi=nav(3);
c=cos(psi); s=sin(psi);
toBody=[c s;-s c];
if mode==15
    centres=[28 -31;23 -57;7 -42];
    direction=[1 1 -1];
    origin=centres(color,:).';
    radial=nav(1:2)-origin;
    rho=max(norm(radial),0.1);
    normal=radial/rho;
    tangent=direction(color)*[-normal(2);normal(1)];
    velocity=1.10*tangent-min(max(0.68*(rho-5),-0.6),0.6)*normal;
    target=origin+5*normal;
    heading=atan2(velocity(2),velocity(1));
    body=toBody*velocity;
elseif mode==18
    [target,heading]=tp_fast_route(mode,color,step);
    limit=[1.24;0.94];
    body=min(max(0.67*toBody*(target-nav(1:2)),-limit),limit);
    if step>=3
        if sensorOK
            clearance=min(max((range-3.0)/1.4,0),1);
            if body(1)>0,body(1)=body(1)*clearance(1);end
            if body(2)>0,body(2)=body(2)*clearance(2);end
            if body(2)<0,body(2)=body(2)*clearance(3);end
        else
            body(:)=0;
        end
    end
else
    [target,heading,transit]=tp_fast_route(mode,color,step);
    offset=target-nav(1:2);
    distance=norm(offset);
    course=atan2(offset(2),offset(1));
    if transit
        heading=course;
    elseif distance>1.8
        blend=min((distance-1.8)/4,1);
        heading=heading+blend*atan2(sin(course-heading),cos(course-heading));
    end
    error=atan2(sin(heading-psi),cos(heading-psi));
    vmax=1.4*(1-0.55*min(abs(error),1));
    velocity=min(0.67*distance,vmax)*offset/max(distance,0.01);
    body=toBody*velocity;
    body(2)=min(max(body(2),-0.70),0.70);
end
cmd=[target;heading;body];
end
