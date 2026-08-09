%% Run the model, create figures, and export a 2-D vehicle animation
clearvars;
close all;
clc;
run('init_robot_params.m');

mdl = 'four_wheel_pid_robot';
if ~isfile([mdl '.slx'])
    run('build_four_wheel_pid_model.m');
    run('init_robot_params.m');
end

outDir = fullfile(pwd,'simulation_results');
if ~isfolder(outDir)
    mkdir(outDir);
end

load_system(mdl);
simOut = sim(mdl);
Log_VX_Ref = simOut.get('Log_VX_Ref');
Log_WZ_Ref = simOut.get('Log_WZ_Ref');
Log_VX_Actual = simOut.get('Log_VX_Actual');
Log_WZ_Actual = simOut.get('Log_WZ_Actual');
Log_X = simOut.get('Log_X');
Log_Y = simOut.get('Log_Y');
Log_Theta = simOut.get('Log_Theta');
Log_Wheel_Ref = simOut.get('Log_Wheel_Ref');
Log_Wheel_Actual = simOut.get('Log_Wheel_Actual');

t = Log_VX_Actual.Time;
vxRef = repmat(Log_VX_Ref.Data(end),size(t));
wzRef = repmat(Log_WZ_Ref.Data(end),size(t));
vx = Log_VX_Actual.Data;
wz = Log_WZ_Actual.Data;
x = Log_X.Data;
y = Log_Y.Data;
theta = Log_Theta.Data;

f1 = figure('Color','w','Position',[100 100 1050 720]);
tiledlayout(2,1,'TileSpacing','compact','Padding','compact');
nexttile;
plot(t,vxRef,'k--','LineWidth',1.6); hold on;
plot(t,vx,'b','LineWidth',1.4); grid on;
ylabel('V_X (m/s)'); legend('Target','Actual','Location','best');
title('Body Velocity Tracking');
nexttile;
plot(t,wzRef,'k--','LineWidth',1.6); hold on;
plot(t,wz,'r','LineWidth',1.4); grid on;
xlabel('Time (s)'); ylabel('\omega_Z (rad/s)');
legend('Target','Actual','Location','best');
exportgraphics(f1,fullfile(outDir,'target_vs_actual_velocity.png'),'Resolution',180);

wa = Log_Wheel_Actual.Data;
tw = Log_Wheel_Actual.Time;
wr = repmat(reshape(Log_Wheel_Ref.Data(end,:),1,[]),numel(tw),1);
f2 = figure('Color','w','Position',[140 120 1100 760]);
tiledlayout(2,2,'TileSpacing','compact','Padding','compact');
labels = {'Left front','Left rear','Right front','Right rear'};
for k = 1:4
    nexttile;
    plot(tw,wr(:,k),'k--','LineWidth',1.4); hold on;
    plot(tw,wa(:,k),'LineWidth',1.3); grid on;
    title(labels{k}); xlabel('Time (s)'); ylabel('\omega (rad/s)');
    legend('Target','Actual','Location','best');
end
exportgraphics(f2,fullfile(outDir,'four_wheel_speed_tracking.png'),'Resolution',180);

f3 = figure('Color','w','Position',[180 140 800 720]);
plot(x,y,'b','LineWidth',2); hold on;
plot(x(1),y(1),'go','MarkerFaceColor','g','MarkerSize',8);
plot(x(end),y(end),'ro','MarkerFaceColor','r','MarkerSize',8);
axis equal; grid on;
xlabel('X (m)'); ylabel('Y (m)');
title('Actual Robot Trajectory (integrated from actual wheel speeds)');
legend('Actual trajectory','Start','End','Location','best');
exportgraphics(f3,fullfile(outDir,'actual_trajectory.png'),'Resolution',180);

% Animated square chassis following the actual trajectory.
gifFile = fullfile(outDir,'robot_motion.gif');
f4 = figure('Color','w','Position',[220 120 850 760]);
margin = max(0.3,0.1*max([range(x),range(y),1]));
xlim([min(x)-margin,max(x)+margin]);
ylim([min(y)-margin,max(y)+margin]);
axis equal; grid on; hold on;
xlabel('X (m)'); ylabel('Y (m)');
title('Four-wheel Robot Motion (actual velocity driven)');
plot(x,y,'Color',[0.78 0.83 0.90],'LineWidth',1.2);
trail = animatedline('Color',[0 0.35 0.85],'LineWidth',2);

L = robot.length; W = robot.width;
bodyLocal = 0.5*[ L  W; L -W; -L -W; -L W]';
body = patch('XData',nan,'YData',nan,'FaceColor',[0.12 0.45 0.85], ...
    'FaceAlpha',0.55,'EdgeColor',[0.02 0.15 0.35],'LineWidth',1.5);
nose = plot(nan,nan,'r-','LineWidth',3);
wheelLength = 2*robot.wheelRadius;
wheelWidth = 0.020;
wheelShape = 0.5*[wheelLength wheelWidth; wheelLength -wheelWidth; ...
    -wheelLength -wheelWidth; -wheelLength wheelWidth]';
wheelCenters = [ robot.wheelbase/2  robot.wheelbase/2 -robot.wheelbase/2 -robot.wheelbase/2; ...
                 robot.track/2    -robot.track/2     robot.track/2    -robot.track/2];
wheels = gobjects(4,1);
for k = 1:4
    wheels(k) = patch('XData',nan,'YData',nan,'FaceColor',[0.08 0.08 0.08], ...
        'EdgeColor','k','LineWidth',1.0);
end

frameIdx = unique(round(linspace(1,numel(t),min(240,numel(t)))));
for n = 1:numel(frameIdx)
    i = frameIdx(n);
    R = [cos(theta(i)) -sin(theta(i)); sin(theta(i)) cos(theta(i))];
    pts = R*bodyLocal + [x(i);y(i)];
    set(body,'XData',pts(1,:),'YData',pts(2,:));
    p0 = [x(i);y(i)];
    p1 = p0 + R*[0.65*L;0];
    set(nose,'XData',[p0(1) p1(1)],'YData',[p0(2) p1(2)]);
    for k = 1:4
        wheelPts = R*(wheelShape + wheelCenters(:,k)) + [x(i);y(i)];
        set(wheels(k),'XData',wheelPts(1,:),'YData',wheelPts(2,:));
    end
    addpoints(trail,x(i),y(i));
    drawnow;
    frame = getframe(f4);
    [img,map] = rgb2ind(frame2im(frame),256);
    if n == 1
        imwrite(img,map,gifFile,'gif','LoopCount',inf,'DelayTime',0.045);
    else
        imwrite(img,map,gifFile,'gif','WriteMode','append','DelayTime',0.045);
    end
end

% Compact numerical summary for verification and later reporting.
ssStart = max(1,round(0.8*numel(t)));
summary.VxTarget = vxRef(end);
summary.VxActualMeanLast20Percent = mean(vx(ssStart:end));
summary.WzTarget = wzRef(end);
summary.WzActualMeanLast20Percent = mean(wz(ssStart:end));
summary.FinalX = x(end);
summary.FinalY = y(end);
summary.FinalHeading = theta(end);
summary.VxRMSE = sqrt(mean((vx-vxRef).^2));
summary.WzRMSE = sqrt(mean((wz-wzRef).^2));
save(fullfile(outDir,'simulation_data.mat'), ...
    't','vxRef','wzRef','vx','wz','x','y','theta','wr','wa','summary');
disp(summary);
close_system(mdl,0);
