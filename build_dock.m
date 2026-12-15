function build_dock(variants)
% Extend copies of the already verified GateFollow and HoldWP1 models.
if nargin<1, variants=["offline","vrx"]; end
here=fileparts(mfilename('fullpath'));
for variant=string(variants)
    mdl=['TP_dock_' char(variant)];
    src=fullfile(here,['TP_auto_' char(variant) '.slx']);
    dst=fullfile(here,[mdl '.slx']);
    if bdIsLoaded(mdl),close_system(mdl,0);end
    copyfile(src,dst,'f');
    load_system(dst);
    set_param(mdl,'InitFcn',sprintf('tp_dock_init(''%s'');',mdl));
    try,set_param([mdl '/n1'],'Text','TP: six gates, HoldWP1, camera/point cloud docking, and lateral exit.');catch,end
    expandMission(mdl);
    wireDock(mdl,variant=="vrx");
    save_system(mdl,dst);
    close_system(mdl,0);
end
end

function expandMission(mdl)
rt=sfroot;
c=rt.find('-isa','Stateflow.Chart','Path',[mdl '/MissionFSM']);
wait=c.find('-isa','Stateflow.State','Name','WaitForNav');
hold=c.find('-isa','Stateflow.State','Name','HoldWP1');
finish=c.find('-isa','Stateflow.State','Name','Complete');
transitions=c.find('-isa','Stateflow.Transition');
for k=1:numel(transitions)
    tr=transitions(k);
    if isequal(tr.Source,hold) && isequal(tr.Destination,finish)
        condition=tr.LabelString;
        tr.delete;
        break
    end
end
wait.LabelString=[wait.LabelString newline 'bay=0; dockHold=0;'];
data(c,'obs','Input',4,'[3 1]');
data(c,'cfg','Input',5,'[13 1]');
data(c,'bay','Output',4,'1');
data(c,'dockHold','Output',5,'1');
for name={'candidate','candidateStart','scanStart','dockStart','match'}
    d=Stateflow.Data(c);d.Name=name{1};d.Scope='Local';d.DataType='double';
end
a=state(c,'BypassEast',5,[770 365 245 105],'');
b=state(c,'BypassNorth',6,[1070 365 245 105],'');
s=state(c,'ScanPlacards',7,[1380 330 300 250],sprintf([ ...
    'candidate=0; candidateStart=-1; scanStart=t;\nduring:\n' ...
    'if tp_dock_ready(nav,7,bay,cfg)\n' ...
    '    match=tp_match_bay(nav,obs,cfg);\n' ...
    '    if match~=candidate, candidate=match; candidateStart=t; end\n' ...
    '    if candidate>0 && t-candidateStart>=0.8, bay=candidate; end\n' ...
    'else\n    candidate=0; candidateStart=-1;\nend']));
p=state(c,'DockApproach',8,[1750 355 260 120],'');
q=state(c,'DockAlign',9,[1750 650 260 120],'');
i=state(c,'DockCrab',10,[1400 650 260 120],'');
h=state(c,'DockHold',11,[1020 620 300 220],sprintf([ ...
    'dockStart=-1; dockHold=0;\nduring:\nif tp_dock_ready(nav,11,bay,cfg)\n' ...
    '    if dockStart<0, dockStart=t; end\n    dockHold=t-dockStart;\n' ...
    'else\n    dockStart=-1; dockHold=0;\nend']));
o=state(c,'DockExit',12,[715 650 240 115],'');
finish.Position=[425 650 210 110];
fault=state(c,'PlacardTimeout',4,[1390 90 260 100],'');
tx(c,hold,a,condition,3,9);
tx(c,a,b,'[tp_dock_ready(nav,5,bay,cfg)]',3,9);
tx(c,b,s,'[tp_dock_ready(nav,6,bay,cfg)]',3,9);
tx(c,s,p,'[bay>0]',3,9);
tx(c,s,fault,'[t-scanStart>40]',0,6);
tx(c,p,q,'[tp_dock_ready(nav,8,bay,cfg)]',6,0);
tx(c,q,i,'[tp_dock_ready(nav,9,bay,cfg)]',9,3);
tx(c,i,h,'[tp_dock_ready(nav,10,bay,cfg)]',9,3);
tx(c,h,o,'[dockHold>=3 && tp_dock_ready(nav,11,bay,cfg)]',9,3);
tx(c,o,finish,'[tp_dock_ready(nav,12,bay,cfg)]',9,3);
end

function wireDock(mdl,isVrx)
rt=sfroot;
f=rt.find('-isa','Stateflow.EMChart','Path',[mdl '/AutoControl']);
f.Script=strrep(strrep(f.Script,'course,dt)','course,dt,bay,cfg)'), ...
    'tp_control(','tp_dock_control(');
f=rt.find('-isa','Stateflow.EMChart','Path',[mdl '/MissionEnded']);
f.Script=strrep(f.Script,'mode>=3','mode==3 || mode==4');
add_block('simulink/Sources/Constant',[mdl '/DockConfig'],'Value','tp_dock_config', ...
    'Position',[265 468 370 500]);
wire(mdl,'DockConfig/1','MissionFSM/5');
wire(mdl,'MissionFSM/4','AutoControl/7');
wire(mdl,'DockConfig/1','AutoControl/8');
if isVrx
    add_block('ros2lib/Subscribe',[mdl '/DockVision'],'topicSource','Specify your own', ...
        'topic','/tp/dock_placards','messageType','geometry_msgs/Vector3', ...
        'Position',[42 456 168 525]);
    add_block('simulink/Signal Routing/Bus Selector',[mdl '/PlacardFields'], ...
        'OutputSignals','x,y,z','Position',[204 461 212 530]);
    add_block('simulink/User-Defined Functions/MATLAB Function',[mdl '/PlacardFresh'], ...
        'Position',[420 452 540 545]);
    f=rt.find('-isa','Stateflow.EMChart','Path',[mdl '/PlacardFresh']);
    f.Script=sprintf([ ...
        'function obs = PlacardFresh(fresh,x,y,z,t)\npersistent last\n' ...
        'if isempty(last), last=-10; end\nif fresh, last=t; end\n' ...
        'if t-last<0.7, obs=[x;y;z]; else, obs=[-10;-10;-10]; end\nend']);
    wire(mdl,'DockVision/2','PlacardFields/1');
    wire(mdl,'DockVision/1','PlacardFresh/1');
    for k=1:3,wire(mdl,sprintf('PlacardFields/%d',k),sprintf('PlacardFresh/%d',k+1));end
    wire(mdl,'Clock/1','PlacardFresh/5');
    wire(mdl,'PlacardFresh/1','MissionFSM/4');
else
    add_block('simulink/Sources/Constant',[mdl '/MockPlacards'], ...
        'Value','atan2(tp_dock_config(11:13),tp_dock_config(5)-tp_dock_config(4))', ...
        'Position',[410 460 552 499]);
    wire(mdl,'MockPlacards/1','MissionFSM/4');
end
set_param([mdl '/AutoJoin'],'Inputs','7');
wire(mdl,'MissionFSM/4','AutoJoin/6');
wire(mdl,'MissionFSM/5','AutoJoin/7');
end

function s=state(c,name,mode,pos,extra)
s=Stateflow.State(c);s.Position=pos;
s.LabelString=sprintf('%s\nentry:\nmode=%d;\n%s',name,mode,extra);
end
function tx(c,a,b,label,from,to)
tr=Stateflow.Transition(c);tr.Source=a;tr.Destination=b;
tr.SourceOClock=from;tr.DestinationOClock=to;tr.LabelString=label;
end
function data(c,name,scope,port,sz)
d=Stateflow.Data(c);d.Name=name;d.Scope=scope;d.Port=port;
d.DataType='double';d.Props.Array.Size=sz;
end
function wire(sys,a,b)
add_line(sys,a,b,'autorouting','on');
end

