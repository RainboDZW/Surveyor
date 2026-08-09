%% Build ROS2-connected version of the tuned four-wheel Simulink plant
clearvars;
close all;
clc;
run('init_robot_params.m');

sourceModel = 'four_wheel_pid_robot';
mdl = 'four_wheel_pid_robot_ros2';
if ~isfile([sourceModel '.slx'])
    run('build_four_wheel_pid_model.m');
end
if bdIsLoaded(sourceModel)
    close_system(sourceModel,0);
end
if bdIsLoaded(mdl)
    close_system(mdl,0);
end
if isfile([mdl '.slx'])
    delete([mdl '.slx']);
end

load_system(sourceModel);
save_system(sourceModel,[mdl '.slx']);
close_system(sourceModel,0);
load_system(mdl);
load_system('ros2lib');

set_param(mdl, ...
    'StopTime','inf', ...
    'InitFcn','run(''init_robot_params.m''); setenv(''ROS_DOMAIN_ID'',''25'');', ...
    'SolverType','Fixed-step', ...
    'Solver','FixedStepDiscrete', ...
    'FixedStep','control.Ts');
try
    set_param(mdl,'EnablePacing','on','PacingRate','1');
catch
    warning('Simulation pacing parameters are unavailable; enable 1x pacing manually.');
end

% Replace manual constants with /cmd_vel ROS2 input subsystem.
vxPorts = get_param([mdl '/VX_Command'],'PortHandles');
wzPorts = get_param([mdl '/WZ_Command'],'PortHandles');
vxLine = get_param(vxPorts.Outport(1),'Line');
wzLine = get_param(wzPorts.Outport(1),'Line');
if vxLine ~= -1
    delete_line(vxLine);
end
if wzLine ~= -1
    delete_line(wzLine);
end
delete_block([mdl '/VX_Command']);
delete_block([mdl '/WZ_Command']);
inputSub = [mdl '/ROS2_CMD_VEL_Input'];
add_block('simulink/Ports & Subsystems/Subsystem',inputSub, ...
    'Position',[30 65 150 165]);
Simulink.SubSystem.deleteContents(inputSub);
add_block('ros2lib/Subscribe',[inputSub '/Subscribe_cmd_vel'], ...
    'topicSource','Specify your own', ...
    'topic','/cmd_vel','messageType','geometry_msgs/Twist', ...
    'sampleTime','control.Ts','Position',[25 30 155 80]);
add_block('simulink/Signal Routing/Bus Selector',[inputSub '/Select_VX_WZ'], ...
    'OutputSignals','linear.x,angular.z','Position',[205 20 335 90]);
add_block('simulink/Sinks/Out1',[inputSub '/VX'], ...
    'Port','1','Position',[395 25 425 45]);
add_block('simulink/Sinks/Out1',[inputSub '/WZ'], ...
    'Port','2','Position',[395 65 425 85]);
add_block('simulink/Sinks/Out1',[inputSub '/Message_Is_New'], ...
    'Port','3','Position',[205 115 235 135]);
add_line(inputSub,'Subscribe_cmd_vel/2','Select_VX_WZ/1');
add_line(inputSub,'Subscribe_cmd_vel/1','Message_Is_New/1');
add_line(inputSub,'Select_VX_WZ/1','VX/1');
add_line(inputSub,'Select_VX_WZ/2','WZ/1');

add_line(mdl,'ROS2_CMD_VEL_Input/1','Wheel_Speed_Kinematics/1','autorouting','on');
add_line(mdl,'ROS2_CMD_VEL_Input/2','Wheel_Speed_Kinematics/2','autorouting','on');
add_line(mdl,'ROS2_CMD_VEL_Input/1','Body_Speed_Mux/1','autorouting','on');
add_line(mdl,'ROS2_CMD_VEL_Input/2','Body_Speed_Mux/3','autorouting','on');
add_line(mdl,'ROS2_CMD_VEL_Input/1','Log_VX_Ref/1','autorouting','on');
add_line(mdl,'ROS2_CMD_VEL_Input/2','Log_WZ_Ref/1','autorouting','on');

% Publish the motor-model output velocity back to Gazebo/ROS2.
outputSub = [mdl '/ROS2_Actual_Velocity_Output'];
add_block('simulink/Ports & Subsystems/Subsystem',outputSub, ...
    'Position',[1240 270 1435 365]);
Simulink.SubSystem.deleteContents(outputSub);
add_block('simulink/Sources/In1',[outputSub '/VX_Actual'], ...
    'Port','1','Position',[25 35 55 55]);
add_block('simulink/Sources/In1',[outputSub '/WZ_Actual'], ...
    'Port','2','Position',[25 85 55 105]);
add_block('ros2lib/Blank Message',[outputSub '/Blank_Twist'], ...
    'messageClass','Message','entityType','geometry_msgs/Twist', ...
    'messageType','geometry_msgs/Twist','Position',[25 145 150 185]);
add_block('simulink/Signal Routing/Bus Assignment',[outputSub '/Assign_Actual_Twist'], ...
    'AssignedSignals','linear.x,angular.z','Position',[205 40 365 160]);
add_block('ros2lib/Publish',[outputSub '/Publish_Actual_Twist'], ...
    'topicSource','Specify your own', ...
    'topic','/simulink/cmd_vel_actual','messageType','geometry_msgs/Twist', ...
    'Position',[415 70 555 125]);
add_line(outputSub,'Blank_Twist/1','Assign_Actual_Twist/1','autorouting','on');
add_line(outputSub,'VX_Actual/1','Assign_Actual_Twist/2','autorouting','on');
add_line(outputSub,'WZ_Actual/1','Assign_Actual_Twist/3','autorouting','on');
add_line(outputSub,'Assign_Actual_Twist/1','Publish_Actual_Twist/1');

add_line(mdl,'Actual_Velocity_And_Odometry/1', ...
    'ROS2_Actual_Velocity_Output/1','autorouting','on');
add_line(mdl,'Actual_Velocity_And_Odometry/2', ...
    'ROS2_Actual_Velocity_Output/2','autorouting','on');

set_param(inputSub,'BackgroundColor','green');
set_param(outputSub,'BackgroundColor','orange');
Simulink.Annotation(mdl, ...
    'ROS2 DOMAIN 25: /cmd_vel -> four wheel PID/M3508 plant -> /simulink/cmd_vel_actual -> Gazebo');

set_param(mdl,'ZoomFactor','FitSystem');
set_param(mdl,'SimulationCommand','update');
save_system(mdl,[mdl '.slx']);
close_system(mdl);
close_system('ros2lib',0);
fprintf('Created and compiled %s.slx\n',mdl);
