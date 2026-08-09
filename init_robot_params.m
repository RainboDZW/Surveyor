%% Four-wheel differential robot parameters
% Run this file before building or simulating the model.

robot.length = 0.170;            % overall chassis length [m]
robot.width = 0.18;              % chassis width [m]
robot.height = 0.08948;          % overall robot height [m]
robot.wheelbase = 0.16374;       % front-to-rear axle distance [m]
robot.track = 0.100;             % left-to-right wheel center span [m]
robot.wheelRadius = 0.033;       % wheel radius [m] (33 mm)
robot.mass = 2.0;                % provisional total mass [kg]

motor.ratedVoltage = 24;         % official rated voltage [V]
motor.gearRatio = 19;            % approximate P19 reduction ratio
motor.noLoadRPM = 482;           % official no-load output speed [rpm]
motor.maxOmega = motor.noLoadRPM * 2*pi/60; % [rad/s]
motor.tau = 0.08;                % assumed equivalent speed time constant [s]

control.Ts = 0.005;              % discrete controller and motor sample time [s]
control.Kp = 0.065;              % tuned wheel-speed PI proportional gain
control.Ki = 1.000;              % tuned wheel-speed PI integral gain
control.Kd = 0.000;              % derivative gain
control.commandLimit = 1.0;      % normalized C620 command [-1, 1]

% Encoder + IMU residual slip detector and compensation.
slip.sensorPeriod = 0.01;        % Gazebo sensor bridge period [s]
slip.accelResidualScale = 1.20;  % acceleration residual normalization [m/s^2]
slip.yawResidualScale = 0.28;    % yaw-rate residual normalization [rad/s]
slip.suspectThreshold = 0.25;    % normalized residual score
slip.confirmThreshold = 0.40;    % normalized residual score
slip.severeThreshold = 1.00;     % normalized residual score
slip.confirmTime = 0.12;         % residual persistence before confirmed slip [s]
slip.armingTime = 2.00;          % ignore a commanded speed transition [s]
slip.recoveryTime = 1.00;        % hysteresis before returning to normal [s]
slip.alphaSuspect = 0.80;        % fixed fallback when SLAM reference is unavailable
slip.alphaConfirmed = 0.55;
slip.alphaSevere = 0.35;
slip.sideReduction = 0.35;       % affected-side traction reduction
slip.yawKp = 0.22;               % gyro yaw stabilization gain
slip.maxYawCorrection = 0.35;    % [rad/s]
slip.accelLimit = 0.55;          % compensated VX slew limit [m/s^2]
slip.yawAccelLimit = 1.20;       % compensated WZ slew limit [rad/s^2]
slip.magNominal = 47.5e-6;       % nominal magnetic field magnitude [tesla]
slip.magMinRatio = 0.70;
slip.magMaxRatio = 1.30;

simulation.stopTime = 20;        % [s]
simulation.Vx = 0.50;            % manually editable command [m/s]
simulation.Wz = 0.40;            % manually editable command [rad/s]

assignin('base','robot',robot);
assignin('base','motor',motor);
assignin('base','control',control);
assignin('base','slip',slip);
assignin('base','simulation',simulation);
