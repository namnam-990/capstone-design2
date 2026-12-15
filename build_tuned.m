function build_tuned
% Build the revised speed profile from the tested fast models.
here=fileparts(mfilename('fullpath'));
for variant=["offline","vrx"]
    source=['TP_fast_' char(variant)];
    model=['TP_tuned_' char(variant)];
    if bdIsLoaded(model),close_system(model,0);end
    destination=fullfile(here,[model '.slx']);
    copyfile(fullfile(here,[source '.slx']),destination,'f');
    load_system(destination);
    set_param(model,'InitFcn',strrep(get_param(model,'InitFcn'),source,model));
    rt=sfroot;
    controller=rt.find('-isa','Stateflow.EMChart','Path',[model '/AutoControl']);
    code=strrep(controller.Script,'tp_fast_cmd(', 'tp_tuned_cmd(');
    controller.Script=strrep(code,'bay,cfg,late,true);','bay,cfg,late,true,true);');
    mission=rt.find('-isa','Stateflow.Chart','Path',[model '/MissionFSM']);
    for name=["SearchApproach","ApproachWP2","ObstacleCorridor"]
        state=mission.find('-isa','Stateflow.State','Name',char(name));
        state.LabelString=strrep(state.LabelString,'tp_fast_ready(', 'tp_tuned_ready(');
    end
    save_system(model);
    close_system(model,0);
end
end
