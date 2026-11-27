function [cfg,p] = a4_setup()
% Imported physical/control numeric values FROM FILE.
% Requested payload ASSUMED; indices and array sizes COMPUTED.
root=fileparts(mfilename('fullpath'));
cfg=jsondecode(fileread(fullfile(root,'arm4_parameters.json')));
% Re-read physical data directly at every build; the exported JSON supplies
% only names, A2 control settings and the reference manifest.
a1=fullfile(fileparts(root),'codexk_arm_a1','arm4');
mp=jsondecode(fileread(fullfile(a1,'mass_properties.json')));
xml=fileread(fullfile(a1,'arm4.xml'));
for k=1:numel(cfg.bodies)
    b=cfg.bodies(k); source=mp.pla.bodies.(b.name);
    cfg.bodies(k).mass=source.mass_kg; cfg.bodies(k).com=source.com_m;
    cfg.bodies(k).inertia=source.inertia_kg_m2;
    tok=regexp(xml,['<body name="' b.name '" pos="([^"]+)"'],'tokens','once');
    cfg.bodies(k).offset=sscanf(tok{1},'%f');
    tok=regexp(xml,['<joint name="' b.joint '" axis="([^"]+)" range="([^"]+)"'],'tokens','once');
    cfg.bodies(k).axis=sscanf(tok{1},'%f'); cfg.bodies(k).limits=sscanf(tok{2},'%f');
end
tok=regexp(xml,'<option gravity="([^"]+)" timestep="([^"]+)"','tokens','once');
cfg.gravity=sscanf(tok{1},'%f'); cfg.dt=str2double(tok{2});
tok=regexp(xml,'armature="([^"]+)"','tokens','once'); cfg.armature=str2double(tok{1});
tok=regexp(xml,'<body name="payload" pos="([^"]+)"','tokens','once');
cfg.payload_offset=sscanf(tok{1},'%f');
bs=cfg.bodies; p=zeros(44,1);
for j=1:3
    p(j)=bs(j+1).mass; p(j+3)=bs(j+1).com(1);
    ii=diag(bs(j+1).inertia); p(6+j:3:15)=ii;
end
p(16)=bs(1).inertia(3,3); p(17)=cfg.armature;
p(18)=-cfg.gravity(3); p(19)=cfg.payload;
p(20)=bs(3).offset(1); p(21)=bs(4).offset(1);
p(22)=cfg.gains.ct.kp(1); p(23)=cfg.gains.ct.kd(1);
p(24:27)=cfg.limits.torque_Nm;
p(28:31)=cfg.limits.position_rad(:,1); p(32:35)=cfg.limits.position_rad(:,2);
p(36:39)=cfg.limits.velocity_rad_s; p(40:43)=cfg.limits.acceleration_rad_s2;
p(44)=cfg.payload_offset(1);
end
