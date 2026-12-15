function build_full(variants)
% Extend the verified docking models with the remainder of the course.
if nargin<1, variants=["offline","vrx"];end
here=fileparts(mfilename('fullpath'));
for variant=string(variants)
    mdl=['TP_full_' char(variant)];
    if bdIsLoaded(mdl),close_system(mdl,0);end
    dst=fullfile(here,[mdl '.slx']);
    copyfile(fullfile(here,['TP_dock_' char(variant) '.slx']),dst,'f');
    load_system(dst);
    set_param(mdl,'InitFcn',sprintf( ...
        'addpath(fileparts(get_param(''%s'',''FileName''))); tp_full_init(''%s'');',mdl,mdl));
    buildChart(mdl);
    wireModel(mdl,variant=="vrx");
    save_system(mdl);
    close_system(mdl,0);
end
end

function buildChart(mdl)
rt=sfroot;
c=rt.find('-isa','Stateflow.Chart','Path',[mdl '/MissionFSM']);
exit=c.find('-isa','Stateflow.State','Name','DockExit');
finish=c.find('-isa','Stateflow.State','Name','Complete');
wait=c.find('-isa','Stateflow.State','Name','WaitForNav');
for tr=c.find('-isa','Stateflow.Transition').'
    if isequal(tr.Source,exit) && isequal(tr.Destination,finish),tr.delete;break;end
end
wait.LabelString=[wait.LabelString newline 'color=1; step=1; turnAngle=0; wp2Hold=0;'];
data(c,'search','Input',6,'[3 1]');
data(c,'color','Output',6,'1');
data(c,'step','Output',7,'1');
data(c,'turnAngle','Output',8,'1');
data(c,'wp2Hold','Output',9,'1');
for name={'done','goodSince','stateStart','radialAngle','previousAngle','signedStep','observed','searchDir'}
    data(c,name{1},'Local',0,'1');
end
route=state(c,'SearchApproach',13,[430 990 290 155],sprintf([ ...
    'step=1; done=0;\nduring:\nif tp_tail_ready(nav,13,color,step)\n' ...
    '    if color==1 && step==1, step=2; else, done=1; end\nend']));
scan=state(c,'IdentifySearchColor',14,[795 990 340 205],sprintf([ ...
    'goodSince=-1; stateStart=t; done=0;\nduring:\n' ...
    'observed=search(color);\n' ...
    'if nav(7)>0.5 && abs(observed)<0.25\n' ...
    '    if goodSince<0, goodSince=t; end\n' ...
    '    done=double(t-goodSince>=0.6);\nelse\n    goodSince=-1; done=0;\nend']));
circle=state(c,'OrbitSearchBuoy',15,[1200 990 350 260],sprintf([ ...
    'turnAngle=0; searchDir=1-2*double(color==3);\n' ...
    'previousAngle=tp_buoy_angle(nav,color);\nduring:\nif nav(7)>0.5\n' ...
    '    radialAngle=tp_buoy_angle(nav,color);\n' ...
    '    signedStep=atan2(sin(radialAngle-previousAngle),cos(radialAngle-previousAngle));\n' ...
    '    if abs(signedStep)<0.20, turnAngle=turnAngle+searchDir*signedStep; end\n' ...
    '    previousAngle=radialAngle;\nend']));
wp=state(c,'ApproachWP2',16,[1620 990 320 155],sprintf([ ...
    'step=1; done=0;\nduring:\nif tp_tail_ready(nav,16,color,step)\n' ...
    '    if step==1, step=2; else, done=1; end\nend']));
hold=state(c,'HoldWP2',17,[1620 1280 320 205],sprintf([ ...
    'goodSince=-1; wp2Hold=0;\nduring:\n' ...
    'if nav(7)>0.5 && hypot(nav(1)+14,nav(2)+20)<=5 && hypot(nav(4),nav(5))<=0.1\n' ...
    '    if goodSince<0, goodSince=t; end\n    wp2Hold=t-goodSince;\n' ...
    'else\n    goodSince=-1; wp2Hold=0;\nend']));
avoid=state(c,'ObstacleCorridor',18,[1200 1280 350 185],sprintf([ ...
    'step=1; done=0;\nduring:\nif tp_tail_ready(nav,18,color,step)\n' ...
    '    if step<11, step=step+1; else, done=1; end\nend']));
fault=state(c,'SearchTimeout',4,[795 1280 300 105],'');
finish.Position=[785 1490 250 110];
tx(c,exit,route,'[tp_dock_ready(nav,12,bay,cfg)]',6,0);
tx(c,route,scan,'[done>0]',3,9);
tx(c,scan,circle,'[done>0]',3,9);
tx(c,scan,fault,'[t-stateStart>25]',6,0);
tx(c,circle,route,'[turnAngle>=2*pi && color<3]{color=color+1;}',0,0);
tx(c,circle,wp,'[turnAngle>=2*pi && color==3]',3,9);
tx(c,wp,hold,'[done>0]',6,0);
tx(c,hold,avoid,'[wp2Hold>=5]',9,3);
tx(c,avoid,finish,'[done>0]',6,3);
end

function wireModel(mdl,isVrx)
rt=sfroot;
c=rt.find('-isa','Stateflow.EMChart','Path',[mdl '/AutoControl']);
c.Script=sprintf([ ...
    'function [X,Y,N,cmd]=Control(nav,mode,gate,vision,course,dt,bay,cfg,color,step,ranges,sensorOK)\n' ...
    'late=zeros(5,1);\nif mode>=13\n' ...
    '    late=tp_tail_cmd(nav,mode,color,step,ranges,sensorOK);\nend\n' ...
    '[w,cmd]=tp_dock_control(nav,mode,min(gate,6),vision,course,dt,bay,cfg,late);\n' ...
    'X=w(1); Y=w(2); N=w(3);\nend']);
if isVrx
    set_param([mdl '/Navigation/GpsSub'],'QOSDepth','5');
    vectorTopic(mdl,'Search','/tp/search_bearings',530,-10);
    vectorTopic(mdl,'Clearance','/tp/clearance',670,20);
else
    constant(mdl,'SearchFresh','zeros(3,1)',[455 550 520 585]);
    constant(mdl,'ClearanceFresh','20*ones(3,1)',[455 670 520 705]);
    constant(mdl,'ClearanceValid','true',[455 730 520 765]);
end
wire(mdl,'SearchFresh/1','MissionFSM/6');
wire(mdl,'MissionFSM/6','AutoControl/9');
wire(mdl,'MissionFSM/7','AutoControl/10');
wire(mdl,'ClearanceFresh/1','AutoControl/11');
if isVrx,valid='ClearanceFresh/2';else,valid='ClearanceValid/1';end
wire(mdl,valid,'AutoControl/12');
set_param([mdl '/AutoJoin'],'Inputs','11');
for k=6:9,wire(mdl,sprintf('MissionFSM/%d',k),sprintf('AutoJoin/%d',k+2));end
path=[mdl '/MissionDisplay'];
add_block('simulink/User-Defined Functions/MATLAB Function',path,'Position',[1150 715 1300 780]);
c=rt.find('-isa','Stateflow.EMChart','Path',path);
c.Script=sprintf(['function draw(a,t)\ncoder.extrinsic(''tp_full_gcs'');\n' ...
    'tp_full_gcs(a,t);\nend']);
wire(mdl,'AutoJoin/1','MissionDisplay/1');
wire(mdl,'Clock/1','MissionDisplay/2');
end

function vectorTopic(mdl,name,topic,y,fallback)
add_block('ros2lib/Subscribe',[mdl '/' name 'Rx'],'topicSource','Specify your own', ...
    'topic',topic,'messageType','geometry_msgs/Vector3','Position',[35 y 180 y+65]);
add_block('simulink/Signal Routing/Bus Selector',[mdl '/' name 'Fields'], ...
    'OutputSignals','x,y,z','Position',[215 y 224 y+65]);
path=[mdl '/' name 'Fresh'];
add_block('simulink/User-Defined Functions/MATLAB Function',path,'Position',[400 y 530 y+75]);
rt=sfroot;
c=rt.find('-isa','Stateflow.EMChart','Path',path);
if fallback<0,outputs='obs';else,outputs='[obs,valid]';end
c.Script=sprintf(['function %s=Fresh(fresh,x,y,z,t)\npersistent last\n' ...
    'if isempty(last),last=-10;end\nif fresh,last=t;end\nvalid=t-last<0.8;\n' ...
    'if valid,obs=[x;y;z];else,obs=%d*ones(3,1);end\nend'],outputs,fallback);
wire(mdl,[name 'Rx/2'],[name 'Fields/1']);
wire(mdl,[name 'Rx/1'],[name 'Fresh/1']);
for k=1:3,wire(mdl,sprintf('%sFields/%d',name,k),sprintf('%sFresh/%d',name,k+1));end
wire(mdl,'Clock/1',[name 'Fresh/5']);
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
d=Stateflow.Data(c);d.Name=name;d.Scope=scope;
if port>0,d.Port=port;end
d.DataType='double';d.Props.Array.Size=sz;
end
function constant(mdl,name,value,pos)
add_block('simulink/Sources/Constant',[mdl '/' name],'Value',value,'Position',pos);
end
function wire(mdl,a,b)
add_line(mdl,a,b,'autorouting','on');
end
