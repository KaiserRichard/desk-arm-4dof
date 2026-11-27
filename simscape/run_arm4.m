% Reproduce exported-reference comparisons entirely within this folder.
% All numeric requirements ASSUMED requested; results COMPUTED.
root=fileparts(mfilename('fullpath')); cd(root);
diary(fullfile(root,'results','matlab_run.log'));
cleanup=onCleanup(@()diary('off'));
record_licences();
static_summary=compare_static();
dynamic_summary=compare_dynamic();
payload_summary=check_payload_switch();
if license('test','Simulink_Control_Design') && license('test','Control_Toolbox')
    linear_summary=linearise_arm4();
end
plot_arm4_results();
assert(static_summary.pass,'Static gate failed');
assert(dynamic_summary.closed_pass,'Closed-loop RMS gate failed');
fprintf('Requested gates passed [COMPUTED].\n');
diary off;
clear cleanup
