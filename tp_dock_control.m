function [q,cmd] = tp_dock_control(nav,mode,gate,vision,course,dt,bay,cfg,late,fast,tuned,margin)
% Discrete W06-style outer position P, inner velocity PI and heading PD.
persistent integral previousMode visual previousSwayCmd previousSurgeCmd
if isempty(integral)
    integral = zeros(2,1);
    previousMode = 0;
    visual = 0;
    previousSwayCmd = 0;
    previousSurgeCmd = 0;
end
x=nav(1); y=nav(2); psi=nav(3); u=nav(4); v=nav(5); r=nav(6);
q=zeros(3,1); cmd=zeros(6,1);
if mode~=previousMode
    integral(:)=0;
    visual=0;
    previousSwayCmd=0;
    previousSurgeCmd=nav(4);
    previousMode=mode;
end
if nav(7)<0.5 || (mode~=1 && mode~=2 && (mode<5 || (mode>12 && nargin<9)))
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
    cruise=0.78;
    if nargin>=10 && fast,cruise=0.99;end
    if nargin>=11 && tuned,cruise=1.06;end
    if nargin>=12 && margin,cruise=1.12;end
    uCmd=cruise*(1-0.48*min(abs(wrap(psiCmd-psi)),1));
    vCmd=0;
elseif mode==2
    % Hold inside the 5 m ring with room for the bow and the buoy radius.
    xn=cfg(1); yn=course(8,2);
    dn=xn-x; de=yn-y; c=cos(psi); s=sin(psi);
    uCmd=clip(0.42*(c*dn+s*de),0.68);
    vCmd=clip(0.42*(-s*dn+c*de),0.40);
    psiCmd=0;
elseif mode<=12
    [target,psiCmd,uMax,vMax]=tp_dock_target(mode,bay,cfg);
    if nargin>=10 && fast && (mode==5 || mode==6)
        bypass=1.13;
        if nargin>=12 && margin,bypass=1.23;end
        uMax=bypass*uMax;
        vMax=bypass*vMax;
    end
    xn=target(1); yn=target(2);
    dn=xn-x; de=yn-y; c=cos(psi); s=sin(psi);
    uCmd=clip(0.48*(c*dn+s*de),uMax);
    vCmd=clip(0.48*(-s*dn+c*de),vMax);
else
    xn=late(1); yn=late(2); psiCmd=late(3);
    uCmd=late(4); vCmd=late(5);
end
if nargin>=9 && (mode==10 || mode==12)
    vCmd=previousSwayCmd+clip(vCmd-previousSwayCmd,0.40*dt);
    previousSwayCmd=vCmd;
end
feed=0;
kp=300;
ki=100;
if nargin>=11 && tuned && (mode==1 || mode>=13)
    change=uCmd-previousSurgeCmd;
    slew=0.66;
    if abs(uCmd)<abs(previousSurgeCmd),slew=1.35;end
    % On a blocked leg obey the LiDAR-imposed zero command immediately.
    if ~(mode==18 && uCmd==0)
        uCmd=previousSurgeCmd+clip(change,slew*dt);
    end
    acceleration=(uCmd-previousSurgeCmd)/dt;
    previousSurgeCmd=uCmd;
    feed=100*uCmd+150*uCmd*abs(uCmd)+145*clip(acceleration,1.5);
    kp=420;
    ki=125;
end
err=[uCmd-u;vCmd-v];
swayFeed=0;
if nargin>=12 && margin && mode==18
    swayFeed=90*vCmd+75*vCmd*abs(vCmd);
end
raw=[kp;300].*err+integral+[feed;swayFeed];
xy=[clip(raw(1),600);clip(raw(2),210)];
integral=integral+dt*([ki;100].*err+0.7*(xy-raw));
integral=[clip(integral(1),420);clip(integral(2),180)];
yawP=1000;
yawD=420;
if nargin>=11 && tuned && (mode==13 || mode==16)
    yawP=1600;
    yawD=650;
end
q=[xy;clip(yawP*wrap(psiCmd-psi)-yawD*r,450)];
cmd=[xn;yn;psiCmd;uCmd;vCmd;visualUsed];
end

function y=wrap(x)
y=atan2(sin(x),cos(x));
end

function y=clip(x,limit)
y=min(max(x,-limit),limit);
end

