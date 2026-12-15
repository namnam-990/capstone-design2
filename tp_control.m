function [q,cmd] = tp_control(nav,mode,gate,vision,course,dt)
% Discrete W06-style outer position P, inner velocity PI and heading PD.
persistent integral previousMode visual
if isempty(integral)
    integral = zeros(2,1);
    previousMode = 0;
    visual = 0;
end
x=nav(1); y=nav(2); psi=nav(3); u=nav(4); v=nav(5); r=nav(6);
q=zeros(3,1); cmd=zeros(6,1);
if mode~=previousMode
    integral(:)=0;
    visual=0;
    previousMode=mode;
end
if nav(7)<0.5 || (mode~=1 && mode~=2)
    integral(:)=0;
    return
end
visualUsed = 0;
if mode==1
    n=course(gate+1,1); e=course(gate+1,2);
    xn=n; yn=e;
    if x>n-1.2 && gate<6
        % Look beyond the centre line after the approach has converged.
        f=min(max((x-n+1.2)/3,0),0.4);
        xn=n+f*(course(gate+2,1)-n);
        yn=e+f*(course(gate+2,2)-e);
    end
    north=max(0.9,xn-x);
    east=yn-y;
    psiCmd=max(-0.62,min(0.62,atan2(east,north)));
    if vision(2)>0.5 && n-x>2.0 && n-x<8.0
        expected=wrap(atan2(e-y,max(n-x,0.1))-psi);
        difference=wrap(vision(1)-expected);
        if abs(difference)<0.35
            visual=0.8*visual+0.2*max(-0.09,min(0.09,0.28*difference));
            visualUsed=1;
        end
    end
    if visualUsed==0, visual=0.85*visual; end
    psiCmd=wrap(psiCmd+visual);
    uCmd=0.78*(1-0.48*min(abs(wrap(psiCmd-psi)),1));
    vCmd=0;
else
    % Hold 3 m south of the buoy centre, inside the scored 5 m ring.
    xn=course(8,1)-3; yn=course(8,2);
    dn=xn-x; de=yn-y; c=cos(psi); s=sin(psi);
    uCmd=clip(0.42*(c*dn+s*de),0.68);
    vCmd=clip(0.42*(-s*dn+c*de),0.40);
    psiCmd=0;
end
err=[uCmd-u;vCmd-v];
raw=300*err+integral;
xy=[clip(raw(1),600);clip(raw(2),210)];
integral=integral+dt*(100*err+0.7*(xy-raw));
integral=[clip(integral(1),420);clip(integral(2),180)];
q=[xy;clip(1000*wrap(psiCmd-psi)-420*r,450)];
cmd=[xn;yn;psiCmd;uCmd;vCmd;visualUsed];
end

function y=wrap(x)
y=atan2(sin(x),cos(x));
end

function y=clip(x,limit)
y=min(max(x,-limit),limit);
end
