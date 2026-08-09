%% Validate the tuned PI controller in representative chassis commands
clearvars;
close all;
clc;
run('init_robot_params.m');

mdl = 'four_wheel_pid_robot';
if ~isfile([mdl '.slx'])
    run('build_four_wheel_pid_model.m');
    run('init_robot_params.m');
end

load_system(mdl);
originalInitFcn = get_param(mdl,'InitFcn');
set_param(mdl,'InitFcn','');
cleanup = onCleanup(@() restore_model(mdl,originalInitFcn));

% Straight, curved, in-place rotation, faster curve, and reverse turn.
scenarios = [ ...
    0.50  0.00; ...
    0.50  0.40; ...
    0.00  1.00; ...
    1.00  0.80; ...
    0.50 -0.80];
names = ["Straight";"Curve";"Spin";"FastCurve";"ReverseTurn"];

n = size(scenarios,1);
VxRMSE = zeros(n,1);
WzRMSE = zeros(n,1);
VxSettling = zeros(n,1);
WzSettling = zeros(n,1);
VxOvershootPct = zeros(n,1);
WzOvershootPct = zeros(n,1);
FinalVxError = zeros(n,1);
FinalWzError = zeros(n,1);

for i = 1:n
    simulation.Vx = scenarios(i,1);
    simulation.Wz = scenarios(i,2);
    simulation.stopTime = 5;
    assignin('base','simulation',simulation);
    assignin('base','control',control);
    assignin('base','robot',robot);
    assignin('base','motor',motor);
    simOut = sim(mdl);
    vxLog = simOut.get('Log_VX_Actual');
    wzLog = simOut.get('Log_WZ_Actual');
    t = vxLog.Time;
    vx = vxLog.Data;
    wz = wzLog.Data;
    vxRef = scenarios(i,1);
    wzRef = scenarios(i,2);
    VxRMSE(i) = sqrt(mean((vx-vxRef).^2));
    WzRMSE(i) = sqrt(mean((wz-wzRef).^2));
    VxSettling(i) = settling_time(t,vx,vxRef);
    WzSettling(i) = settling_time(t,wz,wzRef);
    VxOvershootPct(i) = overshoot_pct(vx,vxRef);
    WzOvershootPct(i) = overshoot_pct(wz,wzRef);
    FinalVxError(i) = abs(mean(vx(round(0.8*end):end))-vxRef);
    FinalWzError(i) = abs(mean(wz(round(0.8*end):end))-wzRef);
end

T = table(names,scenarios(:,1),scenarios(:,2),VxRMSE,WzRMSE, ...
    VxSettling,WzSettling,VxOvershootPct,WzOvershootPct, ...
    FinalVxError,FinalWzError, ...
    'VariableNames',{'Scenario','VxTarget','WzTarget','VxRMSE','WzRMSE', ...
    'VxSettling_s','WzSettling_s','VxOvershoot_pct','WzOvershoot_pct', ...
    'FinalVxError','FinalWzError'});
disp(T);

outDir = fullfile(pwd,'simulation_results');
if ~isfolder(outDir)
    mkdir(outDir);
end
writetable(T,fullfile(outDir,'pid_tuning_validation.csv'));

function ts = settling_time(t,y,r)
    tol = max(0.02*abs(r),1e-3);
    outside = find(abs(y-r)>tol,1,'last');
    if isempty(outside)
        ts = 0;
    elseif outside >= numel(t)
        ts = NaN;
    else
        ts = t(outside+1);
    end
end

function os = overshoot_pct(y,r)
    if abs(r)<1e-9
        os = 0;
    else
        projected = sign(r)*y;
        os = max(0,(max(projected)-abs(r))/abs(r)*100);
    end
end

function restore_model(mdl,initFcn)
    if bdIsLoaded(mdl)
        set_param(mdl,'InitFcn',initFcn);
        close_system(mdl,0);
    end
end
