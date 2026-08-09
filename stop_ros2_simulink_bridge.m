%% Stop the ROS2-connected Simulink bridge
mdl = 'four_wheel_pid_robot_ros2';
if bdIsLoaded(mdl)
    set_param(mdl,'SimulationCommand','stop');
    fprintf('Stopped %s.\n',mdl);
end
