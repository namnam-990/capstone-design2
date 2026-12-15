function tp_dock_init(model)
here=fileparts(get_param(model,'FileName'));
addpath(here);
addpath(fullfile(tp_course_folder(),'TP_manual'));
evalin('base','tp_dock_setup');
setappdata(0,'TP_skip_setup',true);
restore=onCleanup(@()setappdata(0,'TP_skip_setup',false));
TP_manual_init(model);
end
