%% Timed cross-machine validation used by the automated test procedure
run('init_robot_params.m');
setenv('ROS_DOMAIN_ID','25');
mdl = 'four_wheel_pid_robot_ros2_slip';
load_system(mdl);
set_param(mdl,'StopTime','60');
try
    set_param(mdl,'EnablePacing','on','PacingRate','1');
catch
end
out = sim(mdl,'StopTime','60');
save(fullfile('simulation_results','slip_integrated_final.mat'),'out');

state = out.Log_Slip_State.Data;
pitch = out.Log_IMU_Pitch.Data;
onSlope = out.Log_On_Slope.Data;
fprintf(['FINAL_MAX_STATE=%.0f MAX_SCORE=%.4f MIN_ALPHA=%.3f ' ...
    'MAX_PITCH_DEG=%.2f SLOPE_CONFIRM_SAMPLES=%d MAG_REJECT=%d ' ...
    'MAX_LEFT=%.4f MAX_RIGHT=%.4f\n'], ...
    max(state),max(out.Log_Slip_Score.Data),min(out.Log_Slip_Alpha.Data), ...
    max(abs(pitch))*180/pi,sum((state>=2)&(onSlope>0.5)), ...
    sum(out.Log_Mag_Valid.Data<0.5), ...
    max(out.Log_Left_Slip_Score.Data),max(out.Log_Right_Slip_Score.Data));
close_system(mdl,0);
