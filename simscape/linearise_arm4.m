function summary=linearise_arm4()
% SCD linearization of the actual native Simscape plant at A2 home.
% Parameters FROM FILE. Finite-difference step and plotting grid ASSUMED.
% All results, indices and mathematical constants COMPUTED.
root=fileparts(mfilename('fullpath')); cd(root);
assert(license('test','Simulink_Control_Design'),'Simulink Control Design unavailable');
assert(license('test','Control_Toolbox'),'Control System Toolbox unavailable');
if ~bdIsLoaded('arm4_simscape'), load_system(fullfile(root,'arm4_simscape.slx')); end
mdl='arm4_simscape'; mw=get_param(mdl,'ModelWorkspace');
restore=struct('q',getVariable(mw,'q_initial'),'v',getVariable(mw,'v_initial'), ...
    'mode',getVariable(mw,'control_mode'),'input',getVariable(mw,'torque_input'), ...
    'ref',getVariable(mw,'reference_input'));
cleanup=onCleanup(@()reset_model(mdl,restore));
[cfg,p]=a4_setup(); A=readmatrix(fullfile(root,'results','cycle_ct_nominal_import.csv'),'NumHeaderLines',1);
home=A(1,2:5)'; [M,g]=arm4_terms(home,zeros(4,1),p);
assignin(mw,'q_initial',home); assignin(mw,'v_initial',zeros(4,1));
assignin(mw,'control_mode',0); assignin(mw,'torque_input',[0 g';1 g']);
io(1)=linio([mdl '/SelectTorque'],1,'openinput');
io(2)=linio([mdl '/q'],1,'output'); io(3)=linio([mdl '/qd'],1,'output');
opts=linearizeOptions('SampleTime',0);
[P,op,info]=linearize(mdl,io,0,opts);
save(fullfile(root,'results','linearized_plant.mat'),'P','op','info','M','g','home');
assert(size(P,1)==8 && size(P,2)==4,'Unexpected linearized I/O');
G=zeros(4); h=1e-6;
for j=1:4
    d=zeros(4,1); d(j)=h;
    [~,gp]=arm4_terms(home+d,zeros(4,1),p); [~,gm]=arm4_terms(home-d,zeros(4,1),p);
    G(:,j)=(gp-gm)/(2*h);
end
K=[p(22)*M-G,p(23)*M];
Pd=c2d(P,cfg.dt,'zoh'); CL=feedback(Pd,K)*(p(22)*M); Q_fromPlant=CL(1:4,:);
% Also linearize the complete sampled model including its MATLAB Function
% controller, using the position-reference columns for the reported bandwidth.
ref=[home',zeros(1,8)]; assignin(mw,'reference_input',[0 ref;1 ref]);
assignin(mw,'control_mode',1);
ioc(1)=linio([mdl '/Reference'],1,'openinput');
ioc(2)=linio([mdl '/q'],1,'output');
Qall=linearize(mdl,ioc,0,linearizeOptions('SampleTime',cfg.dt)); Q=Qall(:,1:4);
summary.bandwidth_rad_s=zeros(1,4);
for j=1:4, summary.bandwidth_rad_s(j)=bandwidth(Q(j,j)); end
summary.bandwidth_Hz=summary.bandwidth_rad_s/(2*pi);
summary.stable=isstable(Q); summary.sample_time_s=cfg.dt;
summary.linearized_state_count=size(P.A,1); summary.home_rad=home';
% Cross-check the actual linearized plant against the energy-model Jacobian.
w=[1,10,50,100]; H=freqresp(P,w);
err=zeros(size(w));
for k=1:numel(w)
    s=1i*w(k); expected=(s^2*M+G)\eye(4);
    actual=H(1:4,:,k); err(k)=norm(actual-expected,'fro')/norm(expected,'fro');
end
summary.plant_frequency_relative_error=max(err);
Hd=freqresp(Q,w); Ha=freqresp(Q_fromPlant,w); cerr=zeros(size(w));
for k=1:numel(w), cerr(k)=norm(Hd(:,:,k)-Ha(:,:,k),'fro')/norm(Hd(:,:,k),'fro'); end
summary.controller_closure_frequency_relative_error=max(cerr);
summary.numeric_provenance='All numeric results COMPUTED; sampling period FROM FILE';
writetable(table(["yaw";"shoulder";"elbow";"wrist"],summary.bandwidth_rad_s',summary.bandwidth_Hz', ...
    'VariableNames',{'joint','bandwidth_rad_s [COMPUTED]','bandwidth_Hz [COMPUTED]'}),fullfile(root,'results','bandwidth.csv'));
freq=logspace(-1,3,500); H=freqresp(Q,freq);
f=figure('Visible','off'); hold on;
for j=1:4, semilogx(freq/(2*pi),20*log10(abs(squeeze(H(j,j,:))))); end
set(gca,'XScale','log'); yline(-3,'--'); grid on; ylim([-70 5]);
xlabel('Frequency (Hz) [COMPUTED]'); ylabel('Position response (dB) [COMPUTED]');
legend('yaw','shoulder','elbow','wrist'); title('Sampled CT loop about home: position-reference bandwidth');
exportgraphics(f,fullfile(root,'results','bandwidth.png'),'Resolution',160); close(f);
save(fullfile(root,'results','closed_loop_linearization.mat'),'P','Pd','K','Q','Qall','Q_fromPlant','G','M');
fid=fopen(fullfile(root,'results','linearization_summary.json'),'w'); c=onCleanup(@()fclose(fid));
fprintf(fid,'%s',jsonencode(summary,PrettyPrint=true)); disp(summary);
end
function reset_model(mdl,restore)
mw=get_param(mdl,'ModelWorkspace');
assignin(mw,'q_initial',restore.q); assignin(mw,'v_initial',restore.v);
assignin(mw,'control_mode',restore.mode); assignin(mw,'torque_input',restore.input);
assignin(mw,'reference_input',restore.ref);
end
