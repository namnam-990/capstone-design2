function build_margin
% Keep the earlier tuned models available for comparison.
here=fileparts(mfilename('fullpath'));
for variant=["offline","vrx"]
    source=['TP_tuned_' char(variant)];
    model=['TP_margin_' char(variant)];
    if bdIsLoaded(model),close_system(model,0);end
    destination=fullfile(here,[model '.slx']);
    copyfile(fullfile(here,[source '.slx']),destination,'f');
    load_system(destination);
    set_param(model,'InitFcn',strrep(get_param(model,'InitFcn'),source,model));
    rt=sfroot;
    control=rt.find('-isa','Stateflow.EMChart','Path',[model '/AutoControl']);
    code=strrep(control.Script,'ranges,sensorOK);','ranges,sensorOK,true);');
    control.Script=strrep(code,'bay,cfg,late,true,true);','bay,cfg,late,true,true,true);');
    mission=rt.find('-isa','Stateflow.Chart','Path',[model '/MissionFSM']);
    state=mission.find('-isa','Stateflow.State','Name','ObstacleCorridor');
    state.LabelString=strrep(state.LabelString,'nav,18,color,step)','nav,18,color,step,true)');
    save_system(model);
    close_system(model,0);
end
end
