function build_models
here=fileparts(mfilename('fullpath'));
addpath(here);
course=tp_course_folder();
for variant=["offline","vrx"]
    isVrx=variant=="vrx";
    mdl=['TP_auto_' char(variant)];
    file=fullfile(here,[mdl '.slx']);
    original=fullfile(course,'TP_manual',['TP_manual_' char(variant) '.slx']);
    if bdIsLoaded(mdl), close_system(mdl,0); end
    copyfile(original,file,'f');
    load_system(file);
    set_param(mdl,'PostLoadFcn','addpath(fileparts(get_param(bdroot,''FileName'')));', ...
        'InitFcn',sprintf('tp_auto_init(''%s'');',mdl), ...
        'StopFcn',sprintf('TP_manual_stop(''%s'');',mdl));
    if ~isVrx, set_param(mdl,'EnablePacing','off'); end
    if isVrx, expireNav(mdl); end
    % Replace the human's normalized button signals with continuous wrench inputs.
    for i=1:3, delete_line(mdl,sprintf('ManualPad/%d',i),sprintf('Allocation/%d',i)); end
    delete_block([mdl '/ManualPad']);
    a=[mdl '/Allocation'];
    delete_line(a,'gain/1','Alloc/4');
    delete_line(a,'p/1','Alloc/5');
    delete_block([a '/gain']);
    rt=sfroot;
    alloc=rt.find('-isa','Stateflow.EMChart','Path',[a '/Alloc']);
    source=alloc.Script;
    onset=strfind(source,'b = p(1);');
    assert(isscalar(onset));
    alloc.Script=sprintf('function [FL,FR,FB,X,Y,N] = Alloc(Xreq,Yreq,Nreq,p)\nX=Xreq; Y=Yreq; N=Nreq;\n%s',source(onset:end));
    wire(a,'p/1','Alloc/4');
    set_param([a '/surge'],'Name','Xreq');
    set_param([a '/sway'],'Name','Yreq');
    set_param([a '/turn'],'Name','Nreq');
    set_param(a,'Position',[780 95 960 260],'Description','W06 three-thruster wrench allocation.');
    plant='MotionModel';
    if isVrx, plant='Thrusters'; end
    set_param([mdl '/' plant],'Position',[1100 95 1280 260]);
    try, set_param([mdl '/n1'],'Text','TP automatic mission: six gates, then HoldWP1.'); catch, end
    addMission(mdl);
    addControls(mdl,isVrx);
    save_system(mdl,file);
    close_system(mdl,0);
end
end

function addMission(mdl)
path=[mdl '/MissionFSM'];
add_block('sflib/Chart',path,'Position',[355 85 555 300]);
rt=sfroot;
ch=rt.find('-isa','Stateflow.Chart','Path',path);
ch.ActionLanguage='MATLAB';
ch.ChartUpdate='DISCRETE';
ch.SampleTime='Ts_tp';
data(ch,{'nav','t','course'},'Input',{'[7 1]','1','[8 2]'});
data(ch,{'mode','gate','holdElapsed'},'Output',{'1','1','1'});
d=Stateflow.Data(ch); d.Name='holdStart'; d.Scope='Local'; d.DataType='double';
wait=state(ch,'WaitForNav',[45 65 205 130],{'mode=0; gate=1; holdElapsed=0;'});
follow=state(ch,'GateFollow',[350 65 295 190],{'mode=1;','during:', ...
    'if nav(7)>0.5 && nav(1)>=course(gate+1,1)+0.18 && abs(nav(2)-course(gate+1,2))<2.9', ...
    '    gate=gate+1;','end'});
holdState=state(ch,'HoldWP1',[350 365 295 206],{'mode=2; holdStart=-1; holdElapsed=0;', ...
    'during:', 'if nav(7)>0.5 && hypot(nav(1)-course(8,1),nav(2)-course(8,2))<=5 && hypot(nav(4),nav(5))<=0.1', ...
    '    if holdStart<0, holdStart=t; end','    holdElapsed=t-holdStart;', ...
    'else','    holdStart=-1; holdElapsed=0;','end'});
finish=state(ch,'Complete',[735 380 145 105],{'mode=3;'});
fault=state(ch,'GateMissed',[730 95 170 108],{'mode=4;'});
tr=Stateflow.Transition(ch);tr.Destination=wait;tr.DestinationOClock=0;tr.SourceEndPoint=[135 35];tr.MidPoint=[135 50];
edge(ch,wait,follow,'[nav(7)>0.5]',3,9);
edge(ch,follow,holdState,'[gate>6]',6,0);
edge(ch,follow,fault,'[gate<=6 && nav(7)>0.5 && nav(1)>course(gate+1,1)+1.8]',3,9);
edge(ch,holdState,finish,'[holdStart>=0 && t-holdStart>=5 && nav(7)>0.5 && hypot(nav(1)-course(8,1),nav(2)-course(8,2))<=5 && hypot(nav(4),nav(5))<=0.1]{holdElapsed=t-holdStart;}',3,9);
end

function addControls(mdl,isVrx)
add_block('simulink/Signal Routing/Mux',[mdl '/NavJoin'],'Inputs','7','Position',[125 80 133 295]);
tags={'x_n','y_n','psi','u','v','r','valid'};
for i=1:7
    name=['Read_' tags{i}];
    y=92+(i-1)*30;
    add_block('simulink/Signal Routing/From',[mdl '/' name], ...
        'GotoTag',tags{i},'Position',[35 y-8 96 y+8]);
    wire(mdl,[name '/1'],sprintf('NavJoin/%d',i));
end
add_block('simulink/Discrete/Zero-Order Hold',[mdl '/NavSample'], ...
    'SampleTime','Ts_tp','Position',[166 132 225 162]);
add_block('simulink/Math Operations/Reshape',[mdl '/NavColumn'], ...
    'OutputDimensionality','Customize','OutputDimensions','[7 1]','Position',[255 132 310 162]);
wire(mdl,'NavJoin/1','NavSample/1');
wire(mdl,'NavSample/1','NavColumn/1');
wire(mdl,'NavColumn/1','MissionFSM/1');
add_block('simulink/Sources/Digital Clock',[mdl '/Clock'],'SampleTime','Ts_tp','Position',[245 185 310 205]);
constant(mdl,'Course','tp_course',[230 223 315 250]);
constant(mdl,'Step','Ts_tp',[485 320 555 347]);
wire(mdl,'Clock/1','MissionFSM/2');
wire(mdl,'Course/1','MissionFSM/3');
if isVrx
    add_block('ros2lib/Subscribe',[mdl '/GateVision'], ...
        'topicSource','Specify your own','topic','/tp/gate_observation', ...
        'messageType','geometry_msgs/Vector3','Position',[50 340 190 418]);
    add_block('simulink/Signal Routing/Bus Selector',[mdl '/GateFields'], ...
        'OutputSignals','x,y','Position',[227 347 235 430]);
    wire(mdl,'GateVision/2','GateFields/1');
    fcn(mdl,'VisionFresh',[310 345 440 438],sprintf([ ...
        'function obs = VisionFresh(isNew,bearing,valid,t)\n' ...
        'persistent last\nif isempty(last), last=-10; end\n' ...
        'if isNew, last=t; end\nobs=[bearing;double(valid>0.5 && t-last<0.7)];\nend']));
    wire(mdl,'GateVision/1','VisionFresh/1');
    wire(mdl,'GateFields/1','VisionFresh/2');
    wire(mdl,'GateFields/2','VisionFresh/3');
    wire(mdl,'Clock/1','VisionFresh/4');
    vision='VisionFresh/1';
else
    constant(mdl,'OfflineVision','[0; 0]',[355 355 440 385]);
    vision='OfflineVision/1';
end
fcn(mdl,'AutoControl',[610 90 733 290],sprintf([ ...
    'function [X,Y,N,cmd] = Control(nav,mode,gate,vision,course,dt)\n' ...
    '[w,cmd]=tp_control(nav,mode,min(gate,6),vision,course,dt);\nX=w(1); Y=w(2); N=w(3);\nend']));
src={'NavColumn/1','MissionFSM/1','MissionFSM/2',vision,'Course/1','Step/1'};
for i=1:6,wire(mdl,src{i},sprintf('AutoControl/%d',i));end
for i=1:3,wire(mdl,sprintf('AutoControl/%d',i),sprintf('Allocation/%d',i));end
add_block('simulink/Signal Routing/Mux',[mdl '/AutoJoin'],'Inputs','5','Position',[970 380 978 540]);
src={'NavColumn/1','MissionFSM/1','MissionFSM/2','MissionFSM/3','AutoControl/4'};
for i=1:5,wire(mdl,src{i},sprintf('AutoJoin/%d',i));end
add_block('simulink/Sinks/To Workspace',[mdl '/AutoLog'],'VariableName','log_auto', ...
    'SaveFormat','Timeseries','SampleTime','Ts_tp','Position',[1025 415 1130 457]);
wire(mdl,'AutoJoin/1','AutoLog/1');
set_param([mdl '/GCS'],'Position',[650 620 780 697]);
set_param([mdl '/Logging'],'Position',[1000 620 1130 697]);
fcn(mdl,'MissionEnded',[1150 330 1245 370],sprintf( ...
    'function stop = MissionEnded(mode)\nstop = mode>=3;\nend'));
add_block('simulink/Sinks/Stop Simulation',[mdl '/StopWhenDone'], ...
    'Position',[1310 335 1345 370]);
wire(mdl,'MissionFSM/1','MissionEnded/1');
wire(mdl,'MissionEnded/1','StopWhenDone/1');
if isVrx, set_param([mdl '/Navigation'],'Position',[1150 500 1300 590]); end
end

function expireNav(mdl)
rt=sfroot;
chart=rt.find('-isa','Stateflow.EMChart','Path',[mdl '/Navigation/Nav']);
old=sprintf(['persistent seen_gps seen_odo\n' ...
    'if isempty(seen_gps), seen_gps = false; seen_odo = false; end\n' ...
    'if gps_new, seen_gps = true; end\n' ...
    'if odo_new, seen_odo = true; end\n' ...
    'valid = double(seen_gps && seen_odo);']);
fresh=sprintf(['persistent gps_age odo_age\n' ...
    'if isempty(gps_age), gps_age=100; odo_age=100; end\n' ...
    'gps_age=min(100,gps_age+1); odo_age=min(100,odo_age+1);\n' ...
    'if gps_new, gps_age=0; end\n' ...
    'if odo_new, odo_age=0; end\n' ...
    'valid=double(gps_age<16 && odo_age<16);']);
source=strrep(chart.Script,sprintf('\r\n'),newline);
assert(contains(source,old),'The source Navigation validity logic changed.');
chart.Script=strrep(source,old,fresh);
end

function o=state(chart,name,pos,lines)
o=Stateflow.State(chart);
o.Position=pos;
o.LabelString=strjoin([{name,'entry:'},lines],newline);
end

function edge(ch,a,b,label,src,dst)
tr=Stateflow.Transition(ch);
tr.Source=a;tr.Destination=b;
tr.SourceOClock=src;tr.DestinationOClock=dst;
tr.LabelString=label;
end

function data(chart,names,scope,sizes)
for i=1:numel(names)
    d=Stateflow.Data(chart);
    d.Name=names{i}; d.Scope=scope; d.Port=i;
    d.DataType='double';d.Props.Array.Size=sizes{i};
end
end

function constant(sys,name,value,pos)
add_block('simulink/Sources/Constant',[sys '/' name],'Value',value,'Position',pos);
end

function fcn(sys,name,pos,source)
path=[sys '/' name];
add_block('simulink/User-Defined Functions/MATLAB Function',path,'Position',pos);
rt=sfroot;
o=rt.find('-isa','Stateflow.EMChart','Path',path);
o.Script=source;
end

function wire(sys,a,b)
add_line(sys,a,b,'autorouting','on');
end

