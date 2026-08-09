%% Plot the final ROS2-Simulink slip validation trace.
rootDir = fileparts(mfilename('fullpath'));
resultDir = fullfile(rootDir,'simulation_results','final_validation_20260809');
traceFile = fullfile(resultDir,'measurement_robot_slip_trace_post_fix.csv');
T = readtable(traceFile,'VariableNamingRule','preserve');

t = double(T.sec) + 1e-9*double(T.nanosec);
t = t - t(1);

f = figure('Color','w','Position',[100 100 1050 760]);
tl = tiledlayout(f,3,1,'TileSpacing','compact','Padding','compact');

nexttile;
plot(t,T.score,'b','LineWidth',1.25); hold on;
plot(t,T.left_score,'Color',[0.85 0.25 0.10],'LineWidth',1.0);
plot(t,T.right_score,'Color',[0.10 0.55 0.20],'LineWidth',1.0);
yline(0.25,'--','Suspect'); yline(0.40,'--','Confirm');
grid on; ylabel('Residual score');
legend('Combined','Left','Right','Location','best');

nexttile;
stairs(t,T.state,'k','LineWidth',1.25); hold on;
plot(t,T.alpha,'m','LineWidth',1.25);
grid on; ylim([-0.1 3.1]); ylabel('State / alpha');
legend('Slip state (0-3)','Velocity factor alpha','Location','best');

nexttile;
plot(T.x,T.y,'Color',[0.10 0.35 0.80],'LineWidth',1.4); hold on;
idx = T.state >= 2;
scatter(T.x(idx),T.y(idx),12,[0.90 0.15 0.05],'filled');
axis equal; grid on; xlabel('Odometry x (m)'); ylabel('Odometry y (m)');
legend('Actual trajectory','Confirmed slip','Location','best');

title(tl,'Final encoder + IMU residual slip validation (2026-08-09)');
exportgraphics(f,fullfile(resultDir,'slip_validation_summary.png'),'Resolution',180);
close(f);

summary = table(height(T),max(T.state),max(T.score),max(T.left_score), ...
    max(T.right_score),min(T.alpha),mean(T.mag_valid), ...
    'VariableNames',{'samples','max_state','max_score','max_left_score', ...
    'max_right_score','min_alpha','mag_valid_ratio'});
writetable(summary,fullfile(resultDir,'slip_validation_summary.csv'));
disp(summary);
