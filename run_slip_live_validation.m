%% Wall-clock-controlled live ROS2 validation (avoids fixed simulation-time races)
run('init_robot_params.m');
setenv('ROS_DOMAIN_ID','25');
mdl = 'four_wheel_pid_robot_ros2_slip';
load_system(mdl);
set_param(mdl,'StopTime','inf');
try
    set_param(mdl,'EnablePacing','on','PacingRate','1');
catch
end
set_param(mdl,'SimulationCommand','start');
fprintf('LIVE_VALIDATION_RUNNING\n');
pause(120);
if strcmp(get_param(mdl,'SimulationStatus'),'running')
    set_param(mdl,'SimulationCommand','stop');
end
pause(2);
fprintf('LIVE_VALIDATION_COMPLETE; ROS trace is recorded by slip_event_logger.py\n');
close_system(mdl,0);
