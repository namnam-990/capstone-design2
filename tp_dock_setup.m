% Docking stages reuse the stage-three setup, then add dock geometry.
setup
T_end_tp=265;
% Bypass N/E, bypass north, scan north, marker north, alignment north,
% berth north, exit north, heading, requested identity (1 blue square;
% 2 green circle; 3 red triangle), physical bay East centres.
tp_dock_config=[6.1;4.8;15.3;15.3;29.32;18.7;26;18.7;pi/2;2;-8.6;0;8.6];
% Optional mission input. Clear after the run to restore the default.
if isappdata(0,'TP_dock_identity')
    identity=getappdata(0,'TP_dock_identity');
    assert(isscalar(identity) && any(identity==1:3),'Dock identity must be 1, 2 or 3.');
    tp_dock_config(10)=identity;
end
