%% Plot and summarize the complete 2026-08-09 validation run.
rootDir = fileparts(mfilename('fullpath'));
resultDir = fullfile(rootDir,'simulation_results','full_validation_20260809');
traceFile = fullfile(resultDir,'measurement_robot_adaptive_compensation_trace.csv');
T = readtable(traceFile,'VariableNamingRule','preserve');
t = double(T.sec) + 1e-9*double(T.nanosec);
t = t - t(1);

f = figure('Color','w','Position',[80 80 1100 820]);
tl = tiledlayout(f,4,1,'TileSpacing','compact','Padding','compact');

nexttile;
plot(t,T.score,'b','LineWidth',1.2); hold on;
yline(0.25,'--','Suspect'); yline(0.40,'--','Confirm');
stairs(t,T.state,'k','LineWidth',1.0);
grid on; ylabel('Score / state'); legend('Score','Suspect','Confirm','State');

nexttile;
plot(t,T.request_vx,'k--','LineWidth',1.0); hold on;
plot(t,T.safe_vx,'m','LineWidth',1.2);
plot(t,T.actual_vx,'b','LineWidth',1.0);
plot(t,T.reference_vx,'Color',[0.1 0.6 0.2],'LineWidth',0.9);
grid on; ylabel('Velocity (m/s)');
legend('Request','Safe','Motor actual','SLAM+IMU reference','Location','best');

nexttile;
plot(t,T.alpha,'Color',[0.65 0.05 0.75],'LineWidth',1.2); hold on;
stairs(t,T.reference_valid,'Color',[0.15 0.55 0.15],'LineWidth',1.0);
grid on; ylim([-0.05 1.05]); ylabel('Alpha / valid');
legend('Compensation alpha','Reference valid','Location','best');

nexttile;
plot(T.x,T.y,'b','LineWidth',1.2); hold on;
idx = T.state >= 2;
scatter(T.x(idx),T.y(idx),14,'r','filled');
axis equal; grid on; xlabel('Odometry x (m)'); ylabel('Odometry y (m)');
legend('Actual trajectory','Confirmed slip','Location','best');
title(tl,'Complete Simulink + ROS2 + Gazebo + SLAM validation (2026-08-09)');
exportgraphics(f,fullfile(resultDir,'full_validation_summary.png'),'Resolution',180);
close(f);

motion = T.request_vx > 0.10;
trackingError = T.actual_vx(motion) - T.safe_vx(motion);
summary = table(height(T),max(T.state),max(T.score),min(T.alpha), ...
    sum(motion),sum(motion & T.reference_valid > 0.5), ...
    sqrt(mean(trackingError.^2)),max(abs(T.y)), ...
    'VariableNames',{'samples','max_state','max_score','min_alpha', ...
    'motion_samples','fusion_valid_motion_samples','actual_safe_vx_rmse', ...
    'max_abs_y'});
writetable(summary,fullfile(resultDir,'full_validation_summary.csv'));
disp(summary);
