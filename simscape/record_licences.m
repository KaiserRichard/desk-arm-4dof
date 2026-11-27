function record_licences()
% Licence-test numeric results COMPUTED; installed versions FROM FILE.
root=fileparts(mfilename('fullpath'));
feature=["MATLAB";"SIMULINK";"Simscape";"SimMechanics"; ...
    "Simulink_Control_Design";"Control_Toolbox";"Robotics_System_Toolbox"];
available=false(size(feature));
for k=1:numel(feature), available(k)=license('test',char(feature(k))); end
used=["yes";"yes";"yes";"yes";"yes";"yes";"no"];
writetable(table(feature,available,used,'VariableNames', ...
    {'licence_feature','available [COMPUTED]','used_for_deliverables'}),fullfile(root,'results','licences.csv'));
info=ver; fid=fopen(fullfile(root,'results','installed_toolboxes.txt'),'w'); c=onCleanup(@()fclose(fid));
fprintf(fid,'All numeric version fields [FROM FILE]; licence flags in licences.csv [COMPUTED].\n');
fprintf(fid,'MATLAB %s [FROM FILE]\n',version);
for k=1:numel(info), fprintf(fid,'%s: %s (%s) [FROM FILE]\n',info(k).Name,info(k).Version,info(k).Release); end
end
