# measurement_robot_sim

Ubuntu 22.04 / ROS2 Humble 仿真包。包含四轮差速 URDF、Gazebo 管道世界、2D 激光雷达、IMU、轮编码器、磁力计模拟、SLAM配置、SLAM+IMU地速融合、编码器残差打滑桥、实时补偿日志、事件记录与RViz标记。

## 构建

```bash
cd ~/measurement_robot_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select measurement_robot_sim --symlink-install
source install/setup.bash
```

## 运行

```bash
~/measurement_robot_ws/src/measurement_robot_sim/scripts/start_sim_slam.sh
```

该脚本默认启动 Gazebo GUI、RViz 和 `slam_toolbox`。跨机 ROS 域固定为 `ROS_DOMAIN_ID=25`。速度请求发往 `/cmd_vel_request`；Simulink 返回 `/simulink/cmd_vel_actual`。完整话题表、打滑算法和验证结果见交付包根目录 `README.md`。

地速融合节点 `slam_imu_velocity_fusion.py` 订阅 `/pose` 和 `/imu/data_raw`，发布 `/slip/reference_velocity` 与 `/slip/reference_velocity_valid`。传感器桥向Simulink发布23维 `/slip/sensor_vector`；末三项依次为参考 `VX`、参考 `WZ` 和有效标志。

测试区域快速启动：

```bash
GUI=false START_SLAM=false START_RVIZ=false \
~/measurement_robot_ws/src/measurement_robot_sim/scripts/start_sim_slam.sh \
spawn_x:=2.90 spawn_y:=0.10 spawn_z:=1.22
```
