# Full Validation Report — 2026-08-09

## Environment

- Windows MATLAB/Simulink R2024b
- Ubuntu 22.04 virtual machine
- ROS2 Humble, Gazebo Classic, RViz2, slam_toolbox
- ROS domain: `ROS_DOMAIN_ID=25`

## Wheel-radius update

- Wheel radius changed from `40 mm` to `33 mm` on 2026-08-09.
- All three Simulink models were rebuilt; the PID scenarios were rerun with `33 mm`.
- The ROS2 xacro expanded with a `0.066 m` wheel diameter and the Ubuntu package rebuilt successfully.
- The cross-machine slip metrics later in this report are retained from the earlier full run and were not rerun after this geometry-only update.
- Robot geometry: 170 mm length, 180 mm width, 89.48 mm height, 100 mm track, 163.74 mm wheelbase

## Validation results

| Validation item | Result | Evidence |
|---|---|---|
| Pure Simulink model rebuild | PASS | `four_wheel_pid_robot.slx` regenerated |
| Velocity/trajectory plots and GIF | PASS | Five artifacts regenerated in `simulation_results/` |
| Five-scenario PID validation | PASS | `pid_tuning_validation.csv` and MATLAB log |
| ROS2 base Simulink model build | PASS | Model created and compiled |
| ROS2 slip/fusion Simulink model build | PASS | Model created and compiled |
| ROS2 Python syntax | PASS | `python3 -m py_compile` |
| URDF/Xacro expansion | PASS | Xacro expanded without error |
| ROS2 package build | PASS | `colcon build`: 1 package finished |
| Gazebo/IMU/Lidar/Odom/SLAM nodes | PASS | Nodes and endpoints present |
| Lidar publication rate | PASS | Approximately 9.89 Hz |
| Cross-machine topic endpoints | PASS | Sensor/status/safe/actual endpoints all connected 1-to-1 |
| Slip detection | PASS | Maximum state 2; three confirmed events |
| Safety compensation | PASS | Minimum alpha 0.55 |
| Safe command to motor-model tracking | PASS | VX RMSE 0.002053 m/s |
| SLAM+IMU reference validity | PASS with limitation | Valid for 154 of 227 motion samples |
| Continuous adaptive compensation in the straight pipe | SAFETY FALLBACK | SLAM longitudinal velocity failed direction/magnitude gate, so fixed fallback was correctly used |

## PID metrics

The PID scenarios below were rerun after setting the wheel radius to `33 mm`.

| Scenario | VX RMSE | WZ RMSE | Maximum settling time | Maximum overshoot |
|---|---:|---:|---:|---:|
| Straight | 0.025946 m/s | 0 | 0.14 s | 2.3811% |
| Curve | 0.026420 m/s | 0.040508 rad/s | 0.255 s | 1.3163% |
| Spin | 0 | 0.051892 rad/s | 0.14 s | 2.3811% |
| Fast curve | 0.068467 m/s | 0.084404 rad/s | 0.235 s | 0% |
| Reverse turn | 0.026507 m/s | 0.059202 rad/s | 0.205 s | 1.3175% |

## Final cross-machine slip run

- Command: `VX=0.12 m/s`, `WZ=0`, 25 seconds
- Samples: 2924
- Motion samples: 227
- Fusion-valid motion samples: 154
- Maximum slip state: 2
- Maximum combined score: 0.697464
- Minimum compensation alpha: 0.55
- Confirmed events: 3
- Event positions: `(0.4029,-0.0017)`, `(0.5768,0.0196)`, `(0.8256,0.0808)` m
- Safe-to-actual VX RMSE: 0.002053 m/s
- Maximum absolute lateral odometry displacement: 0.10067 m

Raw data and plot are stored in `simulation_results/full_validation_20260809/`.

## Honest limitation

The straight pipe is longitudinally degenerate for 2D lidar scan matching. During this run the SLAM+IMU reference was often valid in age/covariance but failed the direction or minimum-speed trust gate. The controller therefore used the fixed safety fallback instead of accepting an unsafe near-zero or reversed reference speed. Continuous adaptive alpha was exercised in earlier diagnostic runs, but a trustworthy adaptive-compensation accuracy percentage still requires a feature-rich A/B course or an additional independent ground-speed sensor.
