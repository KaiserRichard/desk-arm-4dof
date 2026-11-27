function summary=compare_dynamic(reuseClosed)
% Read A2 MuJoCo CSVs; all imported values FROM FILE, results COMPUTED.
% Segment duration and RMS gate ASSUMED requested; numerical solver ASSUMED.
root=fileparts(mfilename('fullpath')); cd(root);
if nargin==0, reuseClosed=false; end
build_arm4(); [cfg,p]=a4_setup();
A=readmatrix(fullfile(root,'results','cycle_ct_nominal_import.csv'),'NumHeaderLines',1);
R=readmatrix(fullfile(root,'results','reference_cycle_import.csv'),'NumHeaderLines',1);
assert(isequal(A(:,1),R(:,1)),'Reference time mismatch');
mw=get_param('arm4_simscape','ModelWorkspace');
assignin(mw,'q_initial',A(1,2:5)'); assignin(mw,'v_initial',A(1,6:9)');
assignin(mw,'torque_input',[A(:,1),A(:,10:13)]);
assignin(mw,'reference_input',R); assignin(mw,'control_mode',1);
assignin(mw,'control_params',p);
if reuseClosed
    cached=load(fullfile(root,'results','closed_simulation.mat'),'s'); s=cached.s;
else
    s=sim('arm4_simscape','StopTime',num2str(A(end,1),17));
    save(fullfile(root,'results','closed_simulation.mat'),'s','cfg','p','-v7.3');
end
q=at(s.q_log,A(:,1)); v=at(s.v_log,A(:,1)); tau=at(s.tau_log,A(:,1));
diff=q-A(:,2:5); summary.closed_rms_rad=sqrt(mean(diff.^2,1));
summary.closed_max_rad=max(abs(diff),[],1);
summary.closed_pass=all(summary.closed_rms_rad<=0.001);
summary.duration_s=A(end,1); summary.samples=size(A,1);
summary.peak_torque_difference_Nm=max(abs(tau-A(:,10:13)),[],1);
writejoint(fullfile(root,'results','closed_loop_comparison.csv'),[A(:,1),q,A(:,2:5),diff]);
vn=["time_s [FROM FILE]", "qd_yaw_rad_s [COMPUTED]","qd_shoulder_rad_s [COMPUTED]", ...
    "qd_elbow_rad_s [COMPUTED]","qd_wrist_rad_s [COMPUTED]", ...
    "tau_yaw_Nm [COMPUTED]","tau_shoulder_Nm [COMPUTED]","tau_elbow_Nm [COMPUTED]","tau_wrist_Nm [COMPUTED]"];
writetable(array2table([A(:,1),v,tau],'VariableNames',vn),fullfile(root,'results','closed_velocity_torque.csv'));
f=figure('Visible','off'); tiledlayout(2,1);
nexttile; plot(A(:,1),A(:,2:5),'--'); hold on; plot(A(:,1),q); grid on;
ylabel('Joint angle (rad) [COMPUTED/FROM FILE]'); title('Closed loop: Simscape solid, A2 dashed');
nexttile; plot(A(:,1),diff*1000); grid on; xlabel('Time (s) [FROM FILE]');
ylabel('Difference (mrad) [COMPUTED]'); legend('yaw','shoulder','elbow','wrist');
exportgraphics(f,fullfile(root,'results','closed_loop.png'),'Resolution',160); close(f);

starts=0:0.5:(A(end,1)-0.5);
if starts(end)+0.5<A(end,1)-1e-10, starts=[starts,round((A(end,1)-0.5)/cfg.dt)*cfg.dt]; end
nseg=numel(starts); segmetrics=zeros(nseg,13); allrows=[];
for k=1:nseg
    ix=A(:,1)>=starts(k)-1e-10 & A(:,1)<=starts(k)+0.5+1e-10;
    a=A(ix,:);
    % Reconstruct the local integer tick clock. Subtracting large absolute
    % timestamps can move a held sample just beyond its intended tick.
    t=(0:size(a,1)-1)'*cfg.dt;
    assignin(mw,'q_initial',a(1,2:5)'); assignin(mw,'v_initial',a(1,6:9)');
    assignin(mw,'torque_input',[t,a(:,10:13)]); assignin(mw,'control_mode',0);
    s=sim('arm4_simscape','StopTime','0.5');
    q=at(s.q_log,t); v=at(s.v_log,t); tau=at(s.tau_log,t); d=q-a(:,2:5);
    terr=max(abs(tau-a(:,10:13)),[],'all');
    assert(terr<1e-9,'Replay torque sample did not match A2');
    qerr=max(abs(q(1,:)-a(1,2:5))); verr=max(abs(v(1,:)-a(1,6:9)));
    assert(qerr<1e-7 && verr<1e-7,'Replay initial state did not match A2');
    segmetrics(k,:)=[a(1,1),a(end,1),sqrt(mean(d.^2,1)),max(abs(d),[],1),qerr,verr,terr];
    allrows=[allrows;[a(:,1),q,a(:,2:5),d]]; %#ok<AGROW>
end
summary.open_segment_count=nseg; summary.open_segment_duration_s=0.5;
summary.open_max_segment_rms_rad=max(segmetrics(:,3:6),[],1);
summary.open_max_rad=max(segmetrics(:,7:10),[],1);
summary.open_max_initial_q_error_rad=max(segmetrics(:,11));
summary.open_max_initial_v_error_rad_s=max(segmetrics(:,12));
summary.open_max_replay_torque_error_Nm=max(segmetrics(:,13));
writejoint(fullfile(root,'results','open_loop_comparison.csv'),allrows);
names=["start_s [COMPUTED]","end_s [COMPUTED]", ...
    "rms_yaw_rad [COMPUTED]","rms_shoulder_rad [COMPUTED]","rms_elbow_rad [COMPUTED]","rms_wrist_rad [COMPUTED]", ...
    "max_yaw_rad [COMPUTED]","max_shoulder_rad [COMPUTED]","max_elbow_rad [COMPUTED]","max_wrist_rad [COMPUTED]", ...
    "initial_q_error_rad [COMPUTED]","initial_v_error_rad_s [COMPUTED]","torque_replay_error_Nm [COMPUTED]"];
writetable(array2table(segmetrics,'VariableNames',names),fullfile(root,'results','open_loop_segments.csv'));
f=figure('Visible','off'); plot(allrows(:,1),allrows(:,10:13)*1000); grid on;
xlabel('A2 cycle time (s) [FROM FILE]'); ylabel('Open-loop difference (mrad) [COMPUTED]');
legend('yaw','shoulder','elbow','wrist');
title('Replay segments reset to A2 state at each segment start');
exportgraphics(f,fullfile(root,'results','open_loop.png'),'Resolution',160); close(f);
% Restore the delivered model to a ready-to-run full-cycle closed-loop trial.
assignin(mw,'q_initial',A(1,2:5)'); assignin(mw,'v_initial',A(1,6:9)');
assignin(mw,'torque_input',[A(:,1),A(:,10:13)]); assignin(mw,'control_mode',1);
set_param('arm4_simscape','StopTime',num2str(A(end,1),17)); save_system('arm4_simscape');
summary.numeric_provenance='All numeric metrics COMPUTED; segment duration ASSUMED requested';
fid=fopen(fullfile(root,'results','dynamic_summary.json'),'w'); c=onCleanup(@()fclose(fid));
fprintf(fid,'%s',jsonencode(summary,PrettyPrint=true)); disp(summary);
end
function x=at(ts,t)
[tu,ix]=unique(ts.Time,'last'); data=squeeze(ts.Data);
if size(data,1)~=numel(ts.Time), data=data'; end
x=interp1(tu,data(ix,:),t,'linear');
end
function writejoint(path,x)
names=["time_s [FROM FILE]", ...
    "simscape_yaw_rad [COMPUTED]","simscape_shoulder_rad [COMPUTED]","simscape_elbow_rad [COMPUTED]","simscape_wrist_rad [COMPUTED]", ...
    "a2_yaw_rad [FROM FILE]","a2_shoulder_rad [FROM FILE]","a2_elbow_rad [FROM FILE]","a2_wrist_rad [FROM FILE]", ...
    "difference_yaw_rad [COMPUTED]","difference_shoulder_rad [COMPUTED]","difference_elbow_rad [COMPUTED]","difference_wrist_rad [COMPUTED]"];
writetable(array2table(x,'VariableNames',names),path);
end
