%% Start the ROS2-connected Simulink motor plant at 1x simulation pacing
clearvars;
clc;
run('init_robot_params.m');
setenv('ROS_DOMAIN_ID','25');

mdl = 'four_wheel_pid_robot_ros2';
if ~isfile([mdl '.slx'])
    run('build_four_wheel_pid_ros2_model.m');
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
fprintf(['ROS2 Simulink bridge started on domain 25.\n' ...
    'Input : /cmd_vel (geometry_msgs/Twist)\n' ...
    'Output: /simulink/cmd_vel_actual (geometry_msgs/Twist)\n' ...
    'Use the Simulink Stop button before closing MATLAB.\n']);
