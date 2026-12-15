function tp_full_gcs(a,t)
% Monitoring only. AutoJoin carries measured and commanded values.
persistent G
if ischar(a)
    if strcmp(a,'finish')
        if ~isempty(G) && ~isempty(G.video)
            close(G.video);
            G.video=[];
            if ~isempty(G.frameTimes)
                writematrix(G.frameTimes,[G.recording '.frames.csv']);
            end
        end
        return
    end
    if isequal(getappdata(0,'TP_full_display'),false),return;end
    G=createView();
    return
end
if isequal(getappdata(0,'TP_full_display'),false),return;end
if isempty(G) || ~isgraphics(G.fig) || a(7)<0.5,return;end
if t-G.last<1-1e-8 && a(8)~=3,return;end
G.last=t;
north=a(1); east=a(2); psi=a(3);
lat=G.lat+north/G.northScale; lon=G.lon+east/G.eastScale;
addpoints(G.trail,lat,lon);
set(G.head,'LatitudeData',[lat,lat+4*cos(psi)/G.northScale], ...
    'LongitudeData',[lon,lon+4*sin(psi)/G.eastScale]);
actual=[rad2deg(psi),a(4:5).',north,east];
command=[rad2deg(a(13)),a(14:15).',a(11:12).'];
for k=1:5
    addpoints(G.actual(k),t,actual(k));
    addpoints(G.command(k),t,command(k));
end
labels={'대기','게이트','WP1 정지','완주','임무 실패','WP1 동쪽 우회','북쪽 우회', ...
    '도크 표식 확인','베이 접근','선수각 정렬','옆걸음 진입','베이 정지','도크 탈출', ...
    '탐색 접근','탐색 색 확인','부표 선회','WP2 접근','WP2 정지','장애물·종료 게이트'};
title(G.map,sprintf('%s  |  %.1f s',labels{a(8)+1},t));
drawnow limitrate nocallbacks
if ~isempty(G.video)
    try
        frame=getframe(G.fig);
        writeVideo(G.video,frame.cdata(1:2:end,1:2:end,:));
        G.frameTimes(end+1,:)=[t,double(java.lang.System.currentTimeMillis())];
    catch err
        warning('Course:Video','GCS recording ended at %.1f s (%s).',t,err.message);
        close(G.video);
        G.video=[];
    end
end
end

function G=createView()
delete(findall(0,'Type','figure','Tag','TP_full_gcs'));
G.fig=figure('Name','해양누리 자율운항 GCS','NumberTitle','off','Tag','TP_full_gcs', ...
    'Color','white','Position',[55 90 1250 740]);
G.lat=35.1862095;G.lon=128.5665903;
G.northScale=110944;G.eastScale=91080;
G.last=-inf;
G.video=[];
recording=getappdata(0,'TP_full_recording');
G.recording=char(recording);
G.frameTimes=zeros(0,2);
if ~isempty(recording)
    G.video=VideoWriter(recording,'MPEG-4');
    G.video.FrameRate=1;
    open(G.video);
end
G.map=geoaxes('Parent',G.fig,'Position',[0.065 0.11 0.45 0.82]);
geobasemap(G.map,'satellite');
geolimits(G.map,G.lat+[-57 36]/G.northScale,G.lon+[-84 20]/G.eastScale);
hold(G.map,'on');
G.trail=animatedline(G.map,'Color',[1 0.9 0.1],'LineWidth',2.0);
G.head=geoplot(G.map,NaN,NaN,'r-','LineWidth',3);
names={'선수각 [deg]','전진 속도 [m/s]','횡속도 [m/s]','위치 [m] (북·동)'};
for k=1:4
    ax=axes('Parent',G.fig,'Position',[0.59 0.81-(k-1)*0.235 0.37 0.16]); %#ok<LAXES>
    grid(ax,'on');hold(ax,'on');title(ax,names{k});
    G.actual(k)=animatedline(ax,'Color',[0.09 0.38 0.70],'LineWidth',1.3);
    G.command(k)=animatedline(ax,'Color',[0.09 0.38 0.70],'LineStyle',':','LineWidth',1.3);
    if k==4
        G.actual(5)=animatedline(ax,'Color',[0.75 0.3 0.09],'LineWidth',1.3);
        G.command(5)=animatedline(ax,'Color',[0.75 0.3 0.09],'LineStyle',':','LineWidth',1.3);
        legend(ax,[G.actual(4),G.command(4),G.actual(5),G.command(5)], ...
            {'북 실제','북 지령','동 실제','동 지령'},'Location','best');
        xlabel(ax,'시간 [s]');
    elseif k==1
        legend(ax,[G.actual(1),G.command(1)],{'실제','지령'},'Location','best');
    end
end
end
