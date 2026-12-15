function report=run_full(kind,recorded,profile,runFolder)
% Run the continuous course or inspect a saved SimulationOutput.
if nargin<1,kind='vrx';end
if nargin<3,profile='margin';end
profile=char(profile);
kind=char(kind);
assert(ismember(string(kind),["offline","vrx"]));
assert(ismember(string(profile),["full","fast","tuned","margin"]));
name=[profile '_' kind];
mdl=['TP_' name];
here=fileparts(mfilename('fullpath'));
addpath(here);
folder=fullfile(here,'results');
if nargin>=4 && ~isempty(runFolder),folder=char(runFolder);end
if ~isfolder(folder),mkdir(folder);end
requested=2;
if isappdata(0,'TP_dock_identity'),requested=getappdata(0,'TP_dock_identity');end
if nargin<2 || isempty(recorded)
    load_system(fullfile(here,[mdl '.slx']));
    recording=onCleanup(@()tp_full_gcs('finish',[]));
    o=sim(mdl);
    save(fullfile(folder,[name '_raw.mat']),'o');
else
    input=load(recorded,'o');
    o=input.o;
end
t=o.log_auto.Time;
s=rows(o.log_auto,22);
base=rows(o.log_tp,16);
valid=base(:,15)>0.5;
position=interp1(o.log_tp.Time(valid),base(valid,13:14),t,'linear',NaN);
n=position(:,1); e=position(:,2); heading=s(:,3);
speed=hypot(s(:,4),s(:,5));
phase=s(:,8); searchColor=s(:,19);
wp1=streak(t,(phase==2 | phase==5) & hypot(n-10,e)<=5 & speed<=0.1);
wp2=streak(t,phase==17 & hypot(n+14,e+20)<=5 & speed<=0.1);
axesN=2.45*abs(cos(heading))+1.23*abs(sin(heading));
axesE=2.45*abs(sin(heading))+1.23*abs(cos(heading));
crab=phase==10;
easts=[-8.6 0 8.6];
inside=n-axesN>22.5 & n+axesN<29.5 & abs(e-easts(requested))+axesE<4;
berth=streak(t,phase==11 & inside & speed<=0.1);
dockExit=any(phase==12 & n+axesN<22.5 & speed<=0.1);
centres=[28 -31;23 -57;7 -42];
degrees=zeros(1,3); radius=zeros(3,2);
for k=1:3
    mask=phase==15 & searchColor==k;
    angle=unwrap(atan2(e(mask)-centres(k,2),n(mask)-centres(k,1)));
    if isempty(angle),continue;end
    degrees(k)=rad2deg(angle(end)-angle(1));
    r=hypot(n(mask)-centres(k,1),e(mask)-centres(k,2));
    radius(k,:)=[min(r),max(r)];
end

gatePlan=[-26 0;-20.5 2.6;-15 2.6;-9.5 0;-4 -2.6;1.5 -2.6];
gateCount=0;
last=0;
for k=1:6
    [a,last]=crossing(n,e,gatePlan(k,1),1,last);
    if abs(a-gatePlan(k,2))>=2.9 || isnan(a),break;end
    gateCount=gateCount+1;
end
[entry,gateIdx]=crossing(-e,n,30,1,find(phase==18,1)-1);
[goal,~]=crossing(-e,n,70,1,gateIdx);
overlap=phase==18 & e-axesE<-30 & e+axesE>-70;
entryOverlap=phase==18 & e-axesE<-30 & e+axesE>-30;
goalOverlap=phase==18 & e-axesE<-70 & e+axesE>-70;
margin=[n(overlap)-axesN(overlap)+46;-8-n(overlap)-axesN(overlap); ...
    n(entryOverlap)-axesN(entryOverlap)+21;-9-n(entryOverlap)-axesN(entryOverlap); ...
    n(goalOverlap)-axesN(goalOverlap)+45;-33-n(goalOverlap)-axesN(goalOverlap)];
boundary=~isempty(margin) && all(margin>0);
order=phase([true;diff(phase)~=0]).';
epoch=t([true;diff(phase)~=0]).';
headingError=atan2(sin(s(:,13)-heading),cos(s(:,13)-heading));
window=max(1,round(5/median(diff(t))));
commandStep=abs([inf;diff(unwrap(s(:,13)))]);
steady=movmax(commandStep,[window 0])<deg2rad(0.05) & speed>0.2 & phase>0;
station=(phase==2 | phase==17) & speed<=0.1;
stationError=hypot(s(station,11)-n(station),s(station,12)-e(station));
sensorFolder=folder;
if nargin<4 && ~strcmp(profile,'full'),sensorFolder=fullfile(folder,[profile '_run']);end
contactPath=fullfile(sensorFolder,'full_contacts.log');
contactFree=[];
if strcmp(kind,'vrx') && isfile(contactPath)
    contactFree=isempty(strtrim(fileread(contactPath)));
end
report=struct('kind',kind,'order',order,'state_times',epoch,'gates',gateCount, ...
    'wp1_seconds',wp1,'requested_bay',requested,'bay',max(s(:,17)), ...
    'dock_stop_seconds',berth,'dock_exit',dockExit, ...
    'crab_peak_surge',peak(abs(s(crab,4))),'crab_peak_heading_deg',peak(abs(rad2deg(headingError(crab)))), ...
    'crab_sway_seconds',streak(t,crab & abs(s(:,5))>0.3), ...
    'search_signed_degrees',degrees,'search_radius_min_max',radius,'wp2_seconds',wp2, ...
    'obstacle_entry_north',entry,'goal_north',goal,'boundary_ok',boundary,'boundary_margin_m',min(margin), ...
    'contact_log_empty',contactFree,'elapsed',t(end),'end_pose',[n(end) e(end) rad2deg(heading(end))], ...
    'heading_steady_rms_deg',rms(rad2deg(headingError(steady))),'station_position_rms',rms(stationError), ...
    'surge_rms',rms(s(phase>0,14)-s(phase>0,4)), ...
    'dock_sway_rms',rms(s(crab,15)-s(crab,5)));
expected=[1 2 5 6 7 8 9 10 11 12 13 14 15 13 14 15 13 14 15 16 17 18 3];
report.passed=isequal(order(order~=0),expected) && gateCount==6 && wp1>=4.9 && ...
    report.bay==requested && berth>=2.9 && dockExit && report.crab_peak_surge<=0.25 && ...
    report.crab_peak_heading_deg<=5 && report.crab_sway_seconds>=2 && ...
    all([1 1 -1].*degrees>=357) && all(radius(:,1)>3.8) && all(radius(:,2)<6.2) && wp2>=4.9 && ...
    abs(entry+15)<3.5 && abs(goal+39)<3.5 && boundary && ...
    (strcmp(kind,'offline') || isequal(contactFree,true));
if ismember(string(profile),["tuned","margin"])
    report.world_goal_seconds=[];
    report.world_stop_seconds=[];
    if strcmp(kind,'vrx')
        clockPath=fullfile(sensorFolder,'world_time.json');
        if isfile(clockPath)
            clockLog=jsondecode(fileread(clockPath));
            report.world_goal_seconds=clockLog.world_goal_seconds;
            report.world_stop_seconds=clockLog.world_stop_seconds;
        end
    end
    if strcmp(kind,'vrx')
        report.time_target_met=isscalar(report.world_goal_seconds) && ...
            isfinite(report.world_goal_seconds) && report.world_goal_seconds<=450;
    else
        report.time_target_met=t(end)<=450;
    end
    report.surge_target_met=report.surge_rms<=0.20;
    report.target_passed=report.passed && report.time_target_met && report.surge_target_met;
    if strcmp(profile,'margin') && strcmp(kind,'vrx')
        report.stop_inside_time=isscalar(report.world_stop_seconds) && ...
            isfinite(report.world_stop_seconds) && report.world_stop_seconds<=450;
    end
end
fid=fopen(fullfile(folder,[name '.json']),'w');
fprintf(fid,'%s\n',jsonencode(report,PrettyPrint=true));
fclose(fid);
if bdIsLoaded(mdl),close_system(mdl,0);end
saveTrack(fullfile(folder,[name '_track.png']),n,e,phase);
disp(report);
assert(report.passed,'Course:Unverified','One or more course checks failed. See the saved logs.');
end

function [other,idx]=crossing(axis,lateral,plane,dir,last)
other=NaN;idx=0;
if isempty(last),return;end
i=find(dir*(axis(1:end-1)-plane)<0 & dir*(axis(2:end)-plane)>=0 & (1:numel(axis)-1)'>last,1);
if isempty(i),return;end
idx=i;
fraction=(plane-axis(i))/(axis(i+1)-axis(i));
other=lateral(i)+fraction*(lateral(i+1)-lateral(i));
end

function a=rows(ts,width)
n=numel(ts.Time);
if ts.IsTimeFirst,a=reshape(ts.Data,n,width);else,a=reshape(ts.Data,width,n).';end
end

function sec=streak(t,ok)
edges=diff([false;ok;false]);f=find(edges==1);l=find(edges==-1)-1;
sec=max([0;t(l)-t(f)]);
end

function v=peak(a)
v=NaN;
if ~isempty(a),v=max(a);end
end

function saveTrack(file,n,e,phase)
f=figure('Visible','off','Color','white','Position',[20 20 1050 830]);
clean=onCleanup(@()close(f));
ax=axes(f);hold(ax,'on');grid(ax,'on');axis(ax,'equal');
rectangle(ax,'Position',[-70 -46 40 38],'EdgeColor',[0.35 0.35 0.35],'LineStyle',':');
for k=1:4
    east=-34-10*(k-1);north=-33.5+13*mod(k-1,2);
    rectangle(ax,'Position',[east-0.45 north-11 0.9 22], ...
        'FaceColor',[0.98 0.75 0.25],'EdgeColor','none');
end
for east=[-12.9 -4.3 4.3 12.9]
    plot(ax,[east east],[22.5 29.8],'-','Color',[0.1 0.25 0.5],'LineWidth',2);
end
plot(ax,[-13.2 13.2],[29.8 29.8],'-','Color',[0.1 0.25 0.5],'LineWidth',2);
plot(ax,[-31 -57 -42],[28 23 7],'k+','HandleVisibility','off');
names={'Gates and WP1','Docking','Search orbits','WP2','Obstacles and finish'};
groups={phase<=2,phase>=5 & phase<=12,phase>=13 & phase<=15,phase==16 | phase==17,phase>=18 | phase==3};
lines=gobjects(1,numel(groups));
for k=1:numel(groups)
    east=e;north=n;
    east(~groups{k})=NaN;north(~groups{k})=NaN;
    lines(k)=plot(ax,east,north,'LineWidth',1.7);
end
legend(ax,lines,names,'Location','southoutside','NumColumns',3);
xlabel(ax,'East [m]');ylabel(ax,'North [m]');
title(ax,'Haeyangnuri autonomous course');
exportgraphics(ax,file,'Resolution',170);
end
