function set_arm4_limits(enabled)
% Optional native joint-limit enforcement. Bounds FROM FILE.
% Spring/damper transition parameters are library defaults ASSUMED.
% Disabled for all A2 comparison runs, matching the source model.
assert(isscalar(enabled) && any(enabled==[0 1]),'Use a scalar logical selection');
if ~bdIsLoaded('arm4_simscape'), load_system('arm4_simscape.slx'); end
[cfg,~]=a4_setup(); value='off'; if enabled, value='on'; end
for k=1:numel(cfg.bodies)
    set_param(['arm4_simscape/' cfg.bodies(k).joint], ...
        'LowerLimitSpecify',value,'UpperLimitSpecify',value);
end
end
