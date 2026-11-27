function set_arm4_payload(enabled)
% Switchable native payload body and matching controller-model parameter.
% Selection zero/one ASSUMED; payload mass FROM FILE requested configuration.
assert(isscalar(enabled) && any(enabled==[0 1]),'Use a scalar logical payload selection');
if ~bdIsLoaded('arm4_simscape'), load_system('arm4_simscape.slx'); end
mw=get_param('arm4_simscape','ModelWorkspace');
[cfg,p]=a4_setup(); p(19)=double(enabled)*cfg.payload;
assignin(mw,'payload_enabled',double(enabled)); assignin(mw,'control_params',p);
end
