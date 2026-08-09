mdl = 'four_wheel_pid_robot_ros2_slip';
if bdIsLoaded(mdl)
    set_param(mdl,'SimulationCommand','stop');
    fprintf('Slip-aware ROS2 Simulink bridge stopped.\n');
end
