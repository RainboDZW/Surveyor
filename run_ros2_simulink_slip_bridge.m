%% Start the ROS2-connected Simulink slip detector and compensator
clearvars;
clc;
run('init_robot_params.m');
setenv('ROS_DOMAIN_ID','25');

mdl = 'four_wheel_pid_robot_ros2_slip';
if ~isfile([mdl '.slx'])
    run('build_four_wheel_pid_ros2_slip_model.m');
    run('init_robot_params.m');
    setenv('ROS_DOMAIN_ID','25');
end

load_system(mdl);
open_system(mdl);
set_param(mdl,'StopTime','inf');
try
    set_param(mdl,'EnablePacing','on','PacingRate','1');
catch
end
set_param(mdl,'SimulationCommand','start');
fprintf(['Slip-aware ROS2 Simulink bridge started on domain 25.\n' ...
    'Request : /cmd_vel_request\n' ...
    'Sensors : /slip/sensor_vector\n' ...
    'Safe cmd: /cmd_vel_safe\n' ...
    'Plant   : /simulink/cmd_vel_actual\n' ...
    'Status  : /slip/status\n']);
