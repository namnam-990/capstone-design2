function angle=tp_buoy_angle(nav,color)
centres=[28 -31;23 -57;7 -42];
angle=atan2(nav(2)-centres(color,2),nav(1)-centres(color,1));
end
