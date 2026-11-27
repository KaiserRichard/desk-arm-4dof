function summary=compare_static()
% Numeric source columns carry provenance; derived metrics COMPUTED.
% Gate and zero normalization policy ASSUMED as documented in the report.
root=fileparts(mfilename('fullpath')); cd(root);
build_arm4('static');
T=readmatrix(fullfile(root,'results','static_a2_reference.csv'),'NumHeaderLines',1);
mw=get_param('arm4_static','ModelWorkspace');
result=zeros(size(T,1),16);
for k=1:size(T,1)
    assignin(mw,'q_initial',T(k,3:6)');
    assignin(mw,'payload_enabled',double(T(k,2)>0));
    s=sim('arm4_static','StopTime','0.001');
    g=s.gravity_log.Data(end,:); ref=T(k,7:10);
    err=g-ref; rel=norm(err)/max(norm(ref),eps);
    result(k,:)=[T(k,1:6),ref,g,norm(err),rel];
end
names=["pose [FROM FILE]","payload_kg [FROM FILE]", ...
    "q_yaw_rad [FROM FILE]","q_shoulder_rad [FROM FILE]","q_elbow_rad [FROM FILE]","q_wrist_rad [FROM FILE]", ...
    "a2_yaw_Nm [FROM FILE]","a2_shoulder_Nm [FROM FILE]","a2_elbow_Nm [FROM FILE]","a2_wrist_Nm [FROM FILE]", ...
    "simscape_yaw_Nm [COMPUTED]","simscape_shoulder_Nm [COMPUTED]","simscape_elbow_Nm [COMPUTED]","simscape_wrist_Nm [COMPUTED]", ...
    "absolute_vector_error_Nm [COMPUTED]","relative_vector_error [COMPUTED]"];
writetable(array2table(result,'VariableNames',names),fullfile(root,'results','static_comparison.csv'));
summary.max_relative_error=max(result(:,16));
summary.max_absolute_error_Nm=max(abs(result(:,11:14)-result(:,7:10)),[],'all');
absdiff=abs(result(:,11:14)-result(:,7:10)); ref=result(:,7:10);
nonzero=abs(ref)>1e-12;
summary.max_nonzero_joint_relative_error=max(absdiff(nonzero)./abs(ref(nonzero)));
summary.max_zero_joint_absolute_error_Nm=max(absdiff(~nonzero));
summary.pass=summary.max_relative_error<=0.01 && ...
    summary.max_nonzero_joint_relative_error<=0.01 && summary.max_zero_joint_absolute_error_Nm<1e-10;
summary.poses_per_payload=size(T,1)/2;
f=figure('Visible','off'); tiledlayout(2,1);
nexttile; plot(result(:,7:10),'o'); hold on; plot(result(:,11:14),'+');
ylabel('Gravity torque (N m) [COMPUTED]'); xlabel('Pose/payload case [COMPUTED]'); grid on;
title('A2 code circles; Simscape crosses');
nexttile; semilogy(max(abs(result(:,11:14)-result(:,7:10)),eps));
ylabel('Absolute difference (N m) [COMPUTED]'); xlabel('Pose/payload case [COMPUTED]'); grid on;
exportgraphics(f,fullfile(root,'results','static_gravity.png'),'Resolution',160); close(f);
writejson(fullfile(root,'results','static_summary.json'),summary);
disp(summary);
end
function writejson(path,value)
value.numeric_provenance='All numeric summary fields COMPUTED';
fid=fopen(path,'w'); c=onCleanup(@()fclose(fid)); fprintf(fid,'%s',jsonencode(value,PrettyPrint=true));
end
