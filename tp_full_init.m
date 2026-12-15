function tp_full_init(model)
here=fileparts(get_param(model,'FileName'));
addpath(here,fullfile(tp_course_folder(),'TP_manual'));
evalin('base','tp_dock_setup; T_end_tp=720;');
if isappdata(0,'TP_ros_domain')
    assignin('base','ros_domain_id',char(string(getappdata(0,'TP_ros_domain'))));
end
setappdata(0,'TP_skip_setup',true);
restore=onCleanup(@()setappdata(0,'TP_skip_setup',false));
TP_manual_init(model);
if endsWith(model,'_vrx')
    node=ros2node(sprintf('/tp_start_guard_%d',randi(999999)));
    odom=ros2subscriber(node,'/wamv/sensors/position/ground_truth_odometry','nav_msgs/Odometry');
    msg=receive(odom,8);
    p=msg.pose.pose.position;
    assert(hypot(p.x,p.y+32)<5,'Course:InvalidStart', ...
        'VRX boat is outside the start area (N %.2f, E %.2f). Restart the course.',p.y,p.x);
end
if ~isequal(getappdata(0,'TP_full_display'),false)
    tp_full_gcs('init',[]);
end
end
