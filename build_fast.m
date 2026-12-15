function build_fast
% Make separately runnable speed profiles from the validated full models.
here=fileparts(mfilename('fullpath'));
for variant=["offline","vrx"]
    source=['TP_full_' char(variant)];
    model=['TP_fast_' char(variant)];
    if bdIsLoaded(model),close_system(model,0);end
    output=fullfile(here,[model '.slx']);
    copyfile(fullfile(here,[source '.slx']),output,'f');
    load_system(output);
    init=strrep(get_param(model,'InitFcn'),source,model);
    set_param(model,'InitFcn',init);
    rt=sfroot;
    autopilot=rt.find('-isa','Stateflow.EMChart','Path',[model '/AutoControl']);
    code=strrep(autopilot.Script,'tp_tail_cmd(', 'tp_fast_cmd(');
    autopilot.Script=strrep(code,'bay,cfg,late);','bay,cfg,late,true);');
    mission=rt.find('-isa','Stateflow.Chart','Path',[model '/MissionFSM']);
    for name=["SearchApproach","ApproachWP2","ObstacleCorridor"]
        state=mission.find('-isa','Stateflow.State','Name',char(name));
        state.LabelString=strrep(state.LabelString,'tp_tail_ready(', 'tp_fast_ready(');
    end
    save_system(model);
    close_system(model,0);
end
end
