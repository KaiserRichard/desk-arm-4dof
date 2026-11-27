function summary=check_payload_switch()
% Exercise native payload body and corresponding controller in both modes.
% Binary selection and test duration ASSUMED; measurements COMPUTED.
mdl='arm4_simscape'; root=fileparts(mfilename('fullpath'));
if ~bdIsLoaded(mdl), load_system(fullfile(root,[mdl '.slx'])); end
mw=get_param(mdl,'ModelWorkspace');
restore.q=getVariable(mw,'q_initial'); restore.v=getVariable(mw,'v_initial');
restore.mode=getVariable(mw,'control_mode'); restore.torque=getVariable(mw,'torque_input');
restore.ref=getVariable(mw,'reference_input'); restore.payload=getVariable(mw,'payload_enabled');
restore.p=getVariable(mw,'control_params');
cleanup=onCleanup(@()reset_model(mdl,restore));
home=restore.q; summary.max_hold_error_rad=zeros(1,2);
for enabled=0:1
    set_arm4_payload(enabled);
    assignin(mw,'q_initial',home); assignin(mw,'v_initial',zeros(4,1));
    ref=[home',zeros(1,8)]; assignin(mw,'reference_input',[0 ref;1 ref]);
    assignin(mw,'control_mode',1);
    s=sim(mdl,'StopTime','0.01');
    summary.max_hold_error_rad(enabled+1)=max(abs(s.q_log.Data-home'),[],'all');
end
summary.pass=all(summary.max_hold_error_rad<1e-8);
summary.numeric_provenance='All measurements COMPUTED; selection order off,on ASSUMED';
fid=fopen(fullfile(root,'results','payload_switch_summary.json'),'w'); c=onCleanup(@()fclose(fid));
fprintf(fid,'%s',jsonencode(summary,PrettyPrint=true)); disp(summary);
end
function reset_model(mdl,r)
mw=get_param(mdl,'ModelWorkspace');
assignin(mw,'q_initial',r.q); assignin(mw,'v_initial',r.v);
assignin(mw,'control_mode',r.mode); assignin(mw,'torque_input',r.torque);
assignin(mw,'reference_input',r.ref); assignin(mw,'payload_enabled',r.payload);
assignin(mw,'control_params',r.p);
end
