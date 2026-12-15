function cmd=tp_tuned_cmd(nav,mode,color,step,range,sensorOK,margin)
if nargin<7,margin=false;end
if mode==17
    cmd=tp_fast_cmd(nav,mode,color,step,range,sensorOK);
    return
end
psi=nav(3);
c=cos(psi);s=sin(psi);
toBody=[c s;-s c];
if mode==15
    cmd=tp_fast_cmd(nav,mode,color,step,range,sensorOK);
    radial=nav(1:2)-cmd(1:2);
    % Increase only the tangential part of the orbit velocity.
    center=[28 -31;23 -57;7 -42];
    normal=cmd(1:2)-center(color,:).';
    normal=normal/5;
    direction=1-2*double(color==3);
    orbit=1.17;
    if margin,orbit=1.32;end
    velocity=orbit*direction*[-normal(2);normal(1)]-0.68*radial;
    cmd(3)=atan2(velocity(2),velocity(1));
    cmd(4:5)=toBody*velocity;
    return
end
[target,heading,transit]=tp_tuned_route(mode,color,step,margin);
delta=target-nav(1:2);
distance=norm(delta);
if mode==18
    limit=[1.33;0.98];
    if margin,limit=[1.40;1.08];end
    body=min(max(0.69*toBody*delta,-limit),limit);
    if step>=3
        if sensorOK
            scale=min(max((range-3.0)/1.4,0),1);
            if body(1)>0,body(1)=body(1)*scale(1);end
            if body(2)>0,body(2)=body(2)*scale(2);end
            if body(2)<0,body(2)=body(2)*scale(3);end
        else
            body(:)=0;
        end
    end
else
    course=atan2(delta(2),delta(1));
    if transit
        heading=course;
    elseif mode~=14
        blend=min(max((distance-1.4)/6.6,0),1);
        heading=heading+blend*atan2(sin(course-heading),cos(course-heading));
    end
    error=atan2(sin(heading-psi),cos(heading-psi));
    cruise=1.46;
    if margin,cruise=1.58;end
    cap=cruise*(1-0.46*min(abs(error),1));
    if mode==14,cap=0.55;end
    velocity=min(0.73*distance,cap)*delta/max(distance,0.01);
    body=toBody*velocity;
    body(2)=min(max(body(2),-0.72),0.72);
end
cmd=[target;heading;body];
end
