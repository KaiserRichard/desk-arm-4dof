function plot_arm4_results()
% Publication-size PNGs from measured comparison artifacts, no simulation.
% Numeric data COMPUTED/FROM FILE according to the source column headers.
root=fileparts(mfilename('fullpath')); out=fullfile(root,'results');
S=readmatrix(fullfile(out,'static_comparison.csv'),'NumHeaderLines',1);
C=readmatrix(fullfile(out,'closed_loop_comparison.csv'),'NumHeaderLines',1);
O=readmatrix(fullfile(out,'open_loop_comparison.csv'),'NumHeaderLines',1);
names={'yaw','shoulder','elbow','wrist'};
f=makefigure(); tiledlayout(2,1,'TileSpacing','compact');
nexttile; plot(S(:,7:10),'o','LineWidth',1); hold on;
set(gca,'ColorOrderIndex',1); plot(S(:,11:14),'+','LineWidth',1);
grid on; ylabel('Torque (N m) [COMPUTED/FROM FILE]');
title('Static gravity: A2 code circles, Simscape crosses'); legend(names,'Location','eastoutside');
nexttile; semilogy(max(abs(S(:,11:14)-S(:,7:10)),eps),'LineWidth',1);
grid on; xlabel('Pose/payload case [COMPUTED]'); ylabel('Difference (N m) [COMPUTED]');
exportgraphics(f,fullfile(out,'static_gravity.png'),'Resolution',160); close(f);

f=makefigure(); tiledlayout(2,1,'TileSpacing','compact');
nexttile; plot(C(:,1),C(:,6:9),'--','LineWidth',1); hold on;
set(gca,'ColorOrderIndex',1); plot(C(:,1),C(:,2:5),'LineWidth',1);
grid on; ylabel('Angle (rad) [COMPUTED/FROM FILE]');
title('Closed loop: Simscape solid, A2 dashed'); legend(names,'Location','eastoutside');
nexttile; plot(C(:,1),C(:,10:13)*1000,'LineWidth',1);
grid on; xlabel('Time (s) [FROM FILE]'); ylabel('Difference (mrad) [COMPUTED]');
legend(names,'Location','eastoutside');
exportgraphics(f,fullfile(out,'closed_loop.png'),'Resolution',160); close(f);

f=makefigure(); hold on;
segments=readmatrix(fullfile(out,'open_loop_segments.csv'),'NumHeaderLines',1);
nper=size(O,1)/size(segments,1);
for k=1:size(segments,1)
    ix=(k-1)*nper+(1:nper); set(gca,'ColorOrderIndex',1);
    hh=plot(O(ix,1),O(ix,10:13)*1000,'LineWidth',1);
end
grid on; xlabel('A2 cycle time (s) [FROM FILE]'); ylabel('Difference (mrad) [COMPUTED]');
legend(hh,names,'Location','eastoutside');
title('Open-loop replay: independently initialized segments');
exportgraphics(f,fullfile(out,'open_loop.png'),'Resolution',160); close(f);

if license('test','Control_Toolbox') && isfile(fullfile(out,'closed_loop_linearization.mat'))
    lin=load(fullfile(out,'closed_loop_linearization.mat'),'Q');
    w=logspace(-1,3,500); H=freqresp(lin.Q,w);
    f=makefigure(); hold on;
    for j=1:4, semilogx(w/(2*pi),20*log10(abs(squeeze(H(j,j,:)))),'LineWidth',1.5); end
    set(gca,'XScale','log'); yline(-3,'--'); grid on; ylim([-70 5]);
    xlabel('Frequency (Hz) [COMPUTED]'); ylabel('Position response (dB) [COMPUTED]');
    title('Sampled computed-torque loop about home'); legend(names,'Location','eastoutside');
    exportgraphics(f,fullfile(out,'bandwidth.png'),'Resolution',160); close(f);
end
end
function f=makefigure()
% Plot size and export resolution ASSUMED presentation settings.
f=figure('Visible','off','Color','w','Position',[100 100 1200 800]);
if isprop(f,'Theme'), f.Theme='light'; end
end
