function bay = tp_match_bay(nav,obs,cfg)
% Select the physical bay by bearing after matching both placard attributes.
bay=0;
bearing=obs(cfg(10));
if bearing < -2 || abs(nav(3))>0.15
    return
end
predicted=atan2(cfg(11:13)-nav(2),cfg(5)-nav(1))-nav(3);
difference=atan2(sin(bearing-predicted),cos(bearing-predicted));
[err,index]=min(abs(difference));
if err<0.14, bay=index; end
end
