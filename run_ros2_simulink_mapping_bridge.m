%% Start the original four-wheel PID chain for clean-world mapping.
clearvars;
clc;
run('init_robot_params.m');
setenv('ROS_DOMAIN_ID', '25');

mdl = 'four_wheel_pid_robot_ros2';
conflictingModels = {
    'four_wheel_pid_robot', ...
    'four_wheel_pid_robot_ros2', ...
    'four_wheel_pid_robot_ros2_slip'
};
for index = 1:numel(conflictingModels)
    loadedModel = conflictingModels{index};
    if bdIsLoaded(loadedModel) && ...
            ~strcmp(get_param(loadedModel, 'SimulationStatus'), 'stopped')
        set_param(loadedModel, 'SimulationCommand', 'stop');
    end
end

if ~isfile([mdl '.slx'])
    run('build_four_wheel_pid_ros2_model.m');
    run('init_robot_params.m');
    setenv('ROS_DOMAIN_ID', '25');
end

load_system(mdl);
open_system(mdl);

% Keep keyboard commands separate from Gazebo's actuator topic.  This is
% only a ROS topic adaptation: the teammate's original four-wheel PID and
% motor model remain unchanged, and no slip/yaw compensation is involved.
cmdSub = [mdl '/ROS2_CMD_VEL_Input/Subscribe_cmd_vel'];
set_param(cmdSub, 'topicSource', 'Specify your own', ...
    'topic', '/cmd_vel_request');
set_param(mdl, 'StopTime', 'inf');
try
    set_param(mdl, 'EnablePacing', 'on', 'PacingRate', '1');
catch
end
set_param(mdl, 'SimulationCommand', 'start');
pause(0.2);
if strcmp(get_param(mdl, 'SimulationStatus'), 'stopped')
    error('Mapping Simulink model stopped during startup. Check the Diagnostic Viewer.');
end

fprintf(['ROS2 Simulink mapping controller started on domain 25.\n' ...
    'Keyboard input : /cmd_vel_request\n' ...
    'Gazebo output  : /simulink/cmd_vel_actual\n' ...
    'Controller     : original four-wheel PID (slip compensation disabled)\n' ...
    'Mapping world has visual markers only: no bump collision or encoder-slip injection.\n']);
