function T=inspectTrial(runId,showPlot)
% Inspect one saved Offline or Kinematic Simulation trial, without re-running it.
% runId e.g. "P6/M2_1_corrected_delta"; optional logical showPlot.
% Output T includes config, metrics, paths (m,m,rad) and tick table (SI and ms).
arguments
    runId (1,1) string
    showPlot (1,1) logical = true
end
root=fileparts(fileparts(mfilename('fullpath')));
folder=fullfile(root,"results",runId);
T.config=jsondecode(fileread(fullfile(folder,'run_config.json')));
T.metrics=jsondecode(fileread(fullfile(folder,'metrics.json')));
T.raw=readmatrix(fullfile(folder,'path_raw.csv'),'NumHeaderLines',1);
T.final=readmatrix(fullfile(folder,'path_final.csv'),'NumHeaderLines',1);
T.reference=T.final; T.ticks=table;
if isfile(fullfile(folder,'reference.csv'))
    T.reference=readmatrix(fullfile(folder,'reference.csv'),'NumHeaderLines',1);
end
if isfield(T.metrics,'ticks') && T.metrics.ticks>0
    % Extract a private copy in the host temp directory. Never modify raw archives.
    out=tempname; mkdir(out)
    files=gunzip(fullfile(folder,'ticks.csv.gz'),out);
    T.ticks=readtable(files{1},'VariableNamingRule','preserve');
    assert(height(T.ticks)==T.metrics.ticks)
end
if ~showPlot, return; end
f=figure('Color','w','Name',char(runId)); layout=tiledlayout(f,2,2,'TileSpacing','compact');
nexttile(layout,[2 1]);hold on;
for r=T.config.rectangles_m'
    rectangle('Position',[r(1:2)' (r(3:4)-r(1:2))'],'FaceColor',[.16 .23 .32],'EdgeColor','none');
end
if ~isempty(T.raw),plot(T.raw(:,1),T.raw(:,2),'Color',[.84 .50 .05],'LineWidth',1.3,'DisplayName','Raw');end
if ~isempty(T.reference),plot(T.reference(:,1),T.reference(:,2),'Color',[.10 .44 .64],'LineWidth',1.5,'DisplayName','Reference');end
t=T.ticks;
if height(t)>0
    plot(t.x_next_m,t.y_next_m,'--','Color',[.85 .17 .32],'LineWidth',1.8,'DisplayName','Executed');
end
plot(T.config.start(1),T.config.start(2),'o','MarkerFaceColor',[0 .6 .45],'DisplayName','Start')
plot(T.config.goal(1),T.config.goal(2),'p','MarkerSize',13,'MarkerFaceColor',[.5 .2 .65],'DisplayName','Goal')
axis equal tight; grid on;xlabel('x (m)');ylabel('y (m)');legend('Location','southoutside')
title(runId,'Interpreter','none');
if height(t)>0
    nexttile(layout)
    plot(t.t_s,[t.requested_v t.applied_v t.actual_v]);legend('Request','Applied','Ground')
    grid on;xlabel('Time (s)');ylabel('v (m/s)')
    nexttile(layout)
    plot(t.t_s,t.clearance_lower_m,'LineWidth',1.3);hold on
    yline(T.config.protocol.vehicle.assumed.d_safe_m,'r--','Margin');
    grid on;xlabel('Time (s)');ylabel('Swept clearance bound (m)')
end
title(layout,string(T.metrics.level)+"  /  "+string(T.metrics.evidence)+"  /  "+string(T.metrics.failure_reason),'Interpreter','none')
end
