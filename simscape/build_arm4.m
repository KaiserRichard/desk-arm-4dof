function build_arm4(kind)
% Rebuild native Simscape Multibody arm. All physical values FROM FILE.
% Payload selection ASSUMED requested. Layout, indices, solver tolerances
% and mathematical constants COMPUTED/ASSUMED numerical configuration.
if nargin==0, kind='dynamic'; end
root=fileparts(mfilename('fullpath')); cd(root);
features={'SIMULINK','Simscape','SimMechanics'};
for k=1:numel(features), assert(license('test',features{k}),'Missing %s',features{k}); end
[cfg,p]=a4_setup();
isStatic=strcmp(kind,'static');
if isStatic, mdl='arm4_static'; else, mdl='arm4_simscape'; end
if bdIsLoaded(mdl), close_system(mdl,0); end
load_system('sm_lib'); load_system('nesl_utility'); load_system('fl_lib');
new_system(mdl);
set_param(mdl,'Solver','ode15s','RelTol','1e-8','AbsTol','1e-10', ...
    'MaxStep','0.001','StopTime','0.5','ReturnWorkspaceOutputs','on');
mw=get_param(mdl,'ModelWorkspace');
assignin(mw,'q_initial',zeros(4,1)); assignin(mw,'v_initial',zeros(4,1));
assignin(mw,'payload_enabled',1);
assignin(mw,'control_params',p); assignin(mw,'control_mode',0);
assignin(mw,'torque_input',[0 zeros(1,4);1 zeros(1,4)]);
assignin(mw,'reference_input',[0 zeros(1,12);1 zeros(1,12)]);
world=ab('sm_lib','World Frame','World',[20 40 60 80]);
mech=ab('sm_lib','Mechanism','Gravity',[20 110 80 160]);
set_param(mech,'GravityVector',mat2str(cfg.gravity',17));
solver=ab('nesl_utility','Solver','Solver',[20 200 80 240]);
set_param(solver,'IndexReductionMethod','DerivativeReplacement', ...
    'AutomaticFiltering','on','FilteringTimeConstant','1e-6');
wp=ports(world); sp=ports(solver); gp=ports(mech);
wire(wp.RConn(1),sp.RConn(1)); wire(wp.RConn(1),gp.RConn(1));
last=wp.RConn(1);
if ~isStatic
    add_block('simulink/Sources/From Workspace',[mdl '/Replay'], ...
        'VariableName','torque_input','Interpolate','off','OutputAfterFinalValue','Holding final value','SampleTime',num2str(cfg.dt,17),'Position',[60 500 160 530]);
    add_block('simulink/Sources/From Workspace',[mdl '/Reference'], ...
        'VariableName','reference_input','Interpolate','off','OutputAfterFinalValue','Holding final value','SampleTime',num2str(cfg.dt,17),'Position',[60 570 160 600]);
    add_block('simulink/Signal Routing/Demux',[mdl '/TorqueDemux'],'Outputs','4','Position',[800 480 805 600]);
    add_block('simulink/Signal Routing/Mux',[mdl '/q'],'Inputs','4','Position',[850 80 855 200]);
    add_block('simulink/Signal Routing/Mux',[mdl '/qd'],'Inputs','4','Position',[900 240 905 360]);
    add_block('simulink/Discrete/Zero-Order Hold',[mdl '/SampleQ'],'SampleTime',num2str(cfg.dt,17),'Position',[950 90 1010 120]);
    add_block('simulink/Discrete/Zero-Order Hold',[mdl '/SampleV'],'SampleTime',num2str(cfg.dt,17),'Position',[950 250 1010 280]);
    add_block('simulink/User-Defined Functions/MATLAB Function',[mdl '/ComputedTorque'],'Position',[420 520 590 640]);
    rt=sfroot; chart=rt.find('-isa','Stateflow.EMChart','Path',[mdl '/ComputedTorque']);
    chart.Script=fileread(fullfile(root,'controller_core.m'));
    add_block('simulink/Sources/Constant',[mdl '/Parameters'],'Value','control_params','Position',[260 670 340 700]);
    add_block('simulink/Sources/Constant',[mdl '/Mode'],'Value','control_mode','Position',[620 430 680 460]);
    add_block('simulink/Signal Routing/Switch',[mdl '/SelectTorque'],'Criteria','u2 >= Threshold','Threshold','0.5','Position',[700 490 740 590]);
    add_line(mdl,'SampleQ/1','ComputedTorque/1'); add_line(mdl,'SampleV/1','ComputedTorque/2');
    add_line(mdl,'Reference/1','ComputedTorque/3'); add_line(mdl,'Parameters/1','ComputedTorque/4');
    add_line(mdl,'ComputedTorque/1','SelectTorque/1'); add_line(mdl,'Mode/1','SelectTorque/2');
    add_line(mdl,'Replay/1','SelectTorque/3'); add_line(mdl,'SelectTorque/1','TorqueDemux/1');
    add_line(mdl,'q/1','SampleQ/1'); add_line(mdl,'qd/1','SampleV/1');
    logsignal('q/1','q_log',[1080 80 1150 110]); logsignal('qd/1','v_log',[1080 250 1150 280]);
    logsignal('SelectTorque/1','tau_log',[790 650 860 680]);
else
    add_block('simulink/Signal Routing/Mux',[mdl '/gravity'],'Inputs','4','Position',[850 70 855 200]);
    logsignal('gravity/1','gravity_log',[1000 80 1100 110]);
end
for j=1:4
    y=40+(j-1)*100; body=cfg.bodies(j);
    tr=ab('sm_lib','Rigid','Offset'+string(j),[140 y 180 y+30]);
    set_param(tr,'TranslationMethod','Cartesian','TranslationCartesianOffset',mat2str(body.offset',17));
    pp=ports(tr); wire(last,pp.LConn(1));
    align=ab('sm_lib','Rigid','Axis'+string(j),[210 y 250 y+30]);
    if j>1, set_param(align,'RotationMethod','StandardAxis','RotationStandardAxis','+X','RotationAngle','90'); end
    ap=ports(align); wire(pp.RConn(1),ap.LConn(1));
    joint=ab('sm_lib','Revolute Joint',string(body.joint),[300 y 350 y+50]);
    set_param(joint,'PositionTargetSpecify','on','PositionTargetValue',sprintf('q_initial(%d)',j), ...
        'PositionTargetValueUnits','rad','VelocityTargetSpecify','on', ...
        'VelocityTargetValue',sprintf('v_initial(%d)',j),'VelocityTargetValueUnits','rad/s', ...
        'LowerLimitBound',num2str(body.limits(1),17),'LowerLimitBoundUnits','rad', ...
        'UpperLimitBound',num2str(body.limits(2),17),'UpperLimitBoundUnits','rad', ...
        'LowerLimitSpecify','off','UpperLimitSpecify','off');
    if isStatic
        set_param(joint,'TorqueActuationMode','ComputedTorque','MotionActuationMode','InputMotion','SenseTorqueForce','on');
    else
        set_param(joint,'TorqueActuationMode','InputTorque','SensePosition','on','SenseVelocity','on');
    end
    jp=ports(joint); wire(ap.RConn(1),jp.LConn(1));
    undo=ab('sm_lib','Rigid','BodyAxis'+string(j),[400 y 440 y+30]);
    if j>1, set_param(undo,'RotationMethod','StandardAxis','RotationStandardAxis','+X','RotationAngle','-90'); end
    up=ports(undo); wire(jp.RConn(1),up.LConn(1)); last=up.RConn(1);
    solid=ab('sm_lib','/Brick Solid',string(body.name),[500 y 570 y+50]);
    set_param(solid,'InertiaType','Custom','Mass',num2str(body.mass,17), ...
        'CenterOfMass',mat2str(body.com',17),'MomentsOfInertia',mat2str(diag(body.inertia)',17), ...
        'ProductsOfInertia','[0 0 0]','BrickDimensions','[0.04 0.025 0.025]');
    bp=ports(solid); wire(last,bp.RConn(1));
    if isStatic
        add_block('simulink/Sources/Constant',char(string(mdl)+"/Pose"+j),'Value',sprintf('q_initial(%d)',j),'Position',[40 y+35 90 y+55]);
        c=ab('nesl_utility','Simulink-PS','Motion'+string(j),[220 y+50 260 y+75]);
        set_param(c,'Unit','rad','FilteringAndDerivatives','zero');
        cp=ports(c); add_line(mdl,['Pose' num2str(j) '/1'],['Motion' num2str(j) '/1']); wire(cp.RConn(1),jp.LConn(2));
        out=ab('nesl_utility','PS-Simulink','G'+string(j),[650 y 700 y+30]);
        set_param(out,'Unit','N*m'); op=ports(out); wire(jp.RConn(2),op.LConn(1));
        add_line(mdl,['G' num2str(j) '/1'],['gravity/' num2str(j)]);
    else
        c=ab('nesl_utility','Simulink-PS','Command'+string(j),[100 y+50 140 y+75]);
        set_param(c,'Unit','N*m','FilteringAndDerivatives','zero'); cp=ports(c);
        add_line(mdl,['TorqueDemux/' num2str(j)],['Command' num2str(j) '/1']);
        iface=ab('fl_lib','Rotational Multibody','RotorInterface'+string(j),[200 y+600 260 y+650]); ip=ports(iface);
        inertia=ab('fl_lib','/Inertia','Rotor'+string(j),[340 y+600 390 y+640]);
        set_param(inertia,'inertia',num2str(cfg.armature,17),'w_specify','on', ...
            'w',sprintf('v_initial(%d)',j),'w_unit','rad/s','w_priority','High'); rp=ports(inertia);
        ref=ab('fl_lib','Rotational Reference','RotorReference'+string(j),[140 y+650 170 y+680]); fp=ports(ref);
        wire(ip.RConn(2),rp.LConn(1)); wire(ip.LConn(2),fp.LConn(1));
        plus=ab('fl_lib','PS Add','AddRotorTorque'+string(j),[200 y+400 250 y+440]); pp=ports(plus);
        wire(cp.RConn(1),pp.LConn(1)); wire(ip.LConn(1),pp.LConn(2)); wire(pp.RConn(1),jp.LConn(2));
        % Joint outputs are ordered q, w after its frame port.
        for n=1:2
            out=ab('nesl_utility','PS-Simulink',string(char('Q'+(n-1)*5))+string(j),[650+(n-1)*80 y 700+(n-1)*80 y+30]);
            if n==1, set_param(out,'Unit','rad'); target='q'; else, set_param(out,'Unit','rad/s'); target='qd'; end
            op=ports(out); wire(jp.RConn(n+1),op.LConn(1));
            add_line(mdl,[get_param(out,'Name') '/1'],[target '/' num2str(j)]);
        end
        wire(jp.RConn(3),ip.RConn(1));
    end
end
tr=ab('sm_lib','Rigid','ToolOffset',[600 380 650 420]);
set_param(tr,'TranslationMethod','Cartesian','TranslationCartesianOffset',mat2str(cfg.payload_offset',17));
tp=ports(tr); wire(last,tp.LConn(1));
payload=ab('sm_lib','/Inertia','SwitchablePayload',[700 380 760 420]);
set_param(payload,'InertiaType','PointMass','Mass',sprintf('payload_enabled*%.17g',cfg.payload));
pp=ports(payload); wire(tp.RConn(1),pp.RConn(1));
if ~isStatic && isfile(fullfile(root,'results','cycle_ct_nominal_import.csv'))
    A=readmatrix(fullfile(root,'results','cycle_ct_nominal_import.csv'),'NumHeaderLines',1);
    R=readmatrix(fullfile(root,'results','reference_cycle_import.csv'),'NumHeaderLines',1);
    assignin(mw,'q_initial',A(1,2:5)'); assignin(mw,'v_initial',A(1,6:9)');
    assignin(mw,'torque_input',[A(:,1),A(:,10:13)]);
    assignin(mw,'reference_input',R); assignin(mw,'control_mode',1);
    set_param(mdl,'StopTime',num2str(A(end,1),17));
end
note=Simulink.Annotation(mdl,'Physical values [FROM FILE]. Payload switch [ASSUMED]: model workspace payload_enabled.\nJoint bounds [FROM FILE]; enforcement disabled to match A2. Rotor inertia retained.\nAll layout/solver numeric settings [ASSUMED].');
note.Position=[50 1000 800 1060];
save_system(mdl,fullfile(root,[mdl '.slx']));
fprintf('Built %s\n',mdl);

    function b=ab(lib,pattern,name,pos)
        bb=find_system(lib,'SearchDepth',5,'Type','Block');
        if startsWith(pattern,'/'), ix=endsWith(bb,pattern); else, ix=contains(bb,pattern); end
        matches=bb(ix); assert(isscalar(matches),'Ambiguous block: %s',pattern);
        b=char(string(mdl)+"/"+name); add_block(matches{1},b,'Position',pos);
    end
    function pp=ports(b), pp=get_param(b,'PortHandles'); end
    function wire(a,b), add_line(mdl,a,b,'autorouting','on'); end
    function logsignal(src,name,pos)
        add_block('simulink/Sinks/To Workspace',[mdl '/' name],'VariableName',name,'SaveFormat','Timeseries','Position',pos);
        add_line(mdl,src,[name '/1']);
    end
end
