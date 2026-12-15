function tp_auto_init(model)
here=fileparts(get_param(model,'FileName'));
addpath(here);
courseFolder=tp_course_folder();
addpath(fullfile(courseFolder,'TP_manual'));
evalin('base','setup');
setappdata(0,'TP_skip_setup',true);
restore=onCleanup(@()setappdata(0,'TP_skip_setup',false));
TP_manual_init(model);
end
