# 四轮管道巡检机器人：Simulink + ROS2 Humble + Gazebo + 建图导航

## Mapping & Navigation V2（当前推荐版本）

本版本已经在 Ubuntu 22.04、ROS 2 Humble、Gazebo 11 和 MATLAB R2024b
单机环境中完成联调，包含：

- 真实小车URDF、修正后的四轮轮距/轮径和管道碰撞模型；
- EKF融合轮式里程计与IMU；
- Cartographer 2D建图、坡道扫描门控、持久占据栅格和2.5D先验高程；
- 静态地图 + AMCL定位，以及IMU检测坡顶后的地图坐标重定位；
- 狭窄直管只直行、T型中心原地转向、分支只直行的约束导航；
- 激光前墙触发转弯、转弯提前量、4°滑移补偿和失效安全停车。

已验证的上侧分支路线为：坡顶测试点出发，激光在T型路口前墙约 `0.19 m`
处触发，原地左转约 `94°`，再沿检测到的实际分支中心行驶至
`(x=18.76, y=0.96)`；动作最终返回 `SUCCEEDED`。

### 统一构建

```bash
cd /home/lemonq/Robotic/Surveyor-teammate-fe8b19f
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
export ROS_DOMAIN_ID=25
```

所有ROS终端都必须使用 `ROS_DOMAIN_ID=25`。不要同时启动多个Gazebo实例，也不要
同时运行基础、打滑补偿和建图三个Simulink模型。

### 从起点启动导航

终端1启动Gazebo、AMCL、EKF、约束导航与RViz：

```bash
cd /home/lemonq/Robotic/Surveyor-teammate-fe8b19f
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=25
export GAZEBO_MODEL_DATABASE_URI=""
export GAZEBO_MODEL_PATH=/usr/share/gazebo-11/models

ros2 launch measurement_robot_sim navigation_pipe_constrained.launch.py
```

终端2（或MATLAB命令窗口）启动打滑补偿的四轮控制链：

```bash
cd /home/lemonq/Robotic/Surveyor-teammate-fe8b19f
matlab -sd /home/lemonq/Robotic/Surveyor-teammate-fe8b19f \
  -r "run('run_ros2_simulink_mapping_bridge.m')"
```

若 `ros2 node list | grep four_wheel` 已经有输出，不要重复启动MATLAB模型。

终端3发送T型上侧末端航点：

```bash
source /opt/ros/humble/setup.bash
source /home/lemonq/Robotic/Surveyor-teammate-fe8b19f/install/setup.bash
export ROS_DOMAIN_ID=25

ros2 action send_goal /navigate_to_pose \
  nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 18.76, y: 0.96, z: 0.0}, orientation: {z: 0.7071068, w: 0.7071068}}}}" \
  --feedback
```

终端4实时显示巡航距离（每秒更新一次）：

```bash
source /opt/ros/humble/setup.bash
source /home/lemonq/Robotic/Surveyor-teammate-fe8b19f/install/setup.bash
export ROS_DOMAIN_ID=25
ros2 topic echo /navigation/cruise_distance
```

终端并行显示三种测量结果：`ekf_2d` 为EKF二维轨迹累计，
`wheel_surface` 为编码器坡面累计，`imu_projected` 为编码器行程经IMU俯仰角
投影后的二维距离。每组中的 `s1` 是起点至T型拐弯点，`s2` 是拐弯点至最终
航点，`total` 为两段之和。到达目标后可读取保留的最终结果（即使此时才打开
终端也能收到最后一条）：

```bash
ros2 topic echo /navigation/cruise_distance/final \
  --qos-durability transient_local --once
```

三种算法并行计算，坡顶AMCL重定位不会被误算为编码器行驶距离，T型路口原地转向
也不计入平移距离。兼容数值话题 `/navigation/cruise_distance/segment_1`、
`segment_2` 和 `total` 代表推荐的IMU投影结果；三种总距离另发布在 `ekf_total`、
`wheel_surface_total` 和 `projected_total` 子话题，可用于 `ros2 bag`、rqt_plot
或后续报告界面。

完整建图、坡顶专项测试、地图保存、参数说明和故障排查见
[ROS仿真包README](ros2_deployment/measurement_robot_sim/README.md)。

从场地动力学、建图算法、地图处理、定位、约束导航，到全部典型问题及解决方法的
完整技术复盘见 [建图与导航工作总结](MAPPING_NAVIGATION_README.md)。

最新的参数修改与重新验证结果见 [CHANGELOG.md](CHANGELOG.md)。

本工程实现四轮四电机独立速度闭环、`VX/WZ` 差速运动学、M3508+C620 等效电机、实际速度轨迹与动画，以及“编码器 + IMU 残差”打滑检测和补偿。当前推荐在同一台 Ubuntu 电脑运行 MATLAB/Simulink、ROS2 Humble、Gazebo 和RViz，避免双机DDS与网络延迟带来的额外变量。

## 1. 主要模型

- `four_wheel_pid_robot.slx`：纯 Simulink 四轮 PID、速度曲线、实际轨迹和动画。
- `four_wheel_pid_robot_ros2.slx`：ROS2 基础运动闭环。
- `four_wheel_pid_robot_ros2_slip.slx`：推荐使用，含打滑检测、坡道门控、磁力计门控和速度补偿。
- `init_robot_params.m`：车辆、M3508+C620 等效对象、PID 和打滑阈值。
- `build_four_wheel_pid_ros2_slip_model.m`：从脚本重建最终模型。
- `run_ros2_simulink_slip_bridge.m`：持续运行最终 ROS2-Simulink 桥。
- `run_slip_live_validation.m`：120 秒墙钟验证。
- `plot_slip_validation_results.m`：生成最终验证曲线和统计表。
- `matlab_codegen/slip_controller_core.m`：可由 MATLAB Coder 独立生成 C++ 的检测与补偿核心。
- `ros2_deployment/measurement_robot_cpp_controller`：不依赖 MATLAB 运行时的 ROS2 C++ 部署节点，保持现有话题接口；建图时可通过参数关闭补偿。

PID 当前为 `Kp=0.065, Ki=1.0, Kd=0`。四个轮子各有独立离散 PI/PID 控制器；`Kd=0` 是因为一阶速度对象使用 PI 已能消除稳态误差，微分会放大编码器噪声。

当前 Gazebo 车体已替换为 `小车模型` 中的 SolidWorks 导出网格。CAD 主体长度 `166.056 mm`、整车高度 `89.5 mm`、轮半径 `33 mm`、CAD 质量 `0.753509 kg`；轮轴坐标测得轴距 `100 mm`。原始轮距 `163.876 mm` 会使轮胎外宽约 `190 mm`，超过任务书的 `180 mm` 限制，因此仿真轮距按允许的尺寸微调为 `150 mm`，整车外宽约 `176 mm`。

M3508+C620 使用可替换的一阶速度近似：

```text
G(s) = 50.47 / (0.08 s + 1)
```

其中 `50.47 rad/s` 来自 482 rpm 空载输出转速换算，`0.08 s` 是暂定等效时间常数，不是厂家公布的唯一传函；后续应使用实车阶跃数据重新辨识。

## 2. 数据流与 ROS2 话题

```text
/cmd_vel_request (VX,WZ)
  -> Simulink 编码器+IMU残差检测
  -> 全局降速 + 左右轮差异补偿 + 陀螺仪偏航稳定
  -> 四轮差速逆运动学
  -> 四套 PID + M3508/C620 等效电机
  -> /simulink/cmd_vel_actual
  -> Gazebo 四轮小车
  -> /joint_states + /imu/data_raw + /odom
  -> ROS2 slip_sensor_bridge
  -> /slip/sensor_vector（23维，含SLAM+IMU参考地速）
  -> 返回 Simulink
```

主要接口：

| 话题 | 类型 | 方向/内容 |
|---|---|---|
| `/cmd_vel_request` | `geometry_msgs/Twist` | 键盘、测试脚本或未来 SLAM/导航请求的 `VX/WZ` |
| `/slip/sensor_vector` | `std_msgs/Float64MultiArray` | 4 编码器、IMU、磁力计、里程计和融合地速，共23个固定顺序值 |
| `/pose` | `geometry_msgs/PoseWithCovarianceStamped` | `slam_toolbox` 激光SLAM位姿与协方差 |
| `/slip/reference_velocity` | `geometry_msgs/TwistWithCovarianceStamped` | SLAM位姿差分校正、IMU帧间预测得到的独立地速 |
| `/slip/reference_velocity_valid` | `std_msgs/Bool` | 参考地速是否满足协方差和时效性条件 |
| `/cmd_vel_safe` | `geometry_msgs/Twist` | 打滑补偿后的安全速度 |
| `/simulink/cmd_vel_actual` | `geometry_msgs/Twist` | 四个电机模型反馈换算的实际车体速度 |
| `/slip/status` | `geometry_msgs/Twist` | 状态、综合/左右残差、速度系数、磁力计有效性 |
| `/slip/events`、`/slip/markers` | Pose/Marker | 确认事件与 RViz 标记 |
| `/wheel/odom_adaptive` | `nav_msgs/Odometry` | 打滑时增大协方差的轮速里程计 |

`/slip/status` 编码：`linear.x=state`（0 正常、1 可疑、2 确认、3 严重），`linear.y=score`，`linear.z=alpha`，`angular.x/y=左右残差`，`angular.z=磁力计有效标志`。

## 3. 打滑检测和补偿

检测器比较：

- 编码器推算纵向加速度与 IMU 去重力纵向加速度；
- 左右编码器推算偏航角速度与陀螺仪 `gz`；
- 同侧前后轮差异用于定位受影响侧；
- 四元数估计坡度。在坡道上屏蔽重力敏感的纵向残差，但继续使用偏航/左右轮残差，避免坡道误报同时保留越障打滑检测；
- 磁力计只作航向可信度辅助。磁场模长或航向创新异常时拒绝磁力计，不用它直接判定打滑。

阈值：可疑 `0.25`，确认 `0.40`，严重 `1.00`，确认保持 `0.12 s`。`0.80 / 0.55 / 0.35` 现在只用于SLAM参考无效时的分级安全后备；参考有效时使用实时计算的左右补偿系数。速度输出带加速度和角加速度限幅。

### IMU + 激光SLAM实时补偿

`slam_imu_velocity_fusion.py` 使用 `/pose` 相邻位姿差分获得不依赖轮编码器的车体地速。每次具有正有限协方差的SLAM更新直接校正累计漂移；两次SLAM更新之间用IMU去重力纵向加速度短时预测。该结构不填写虚构的卡尔曼过程噪声或实车IMU零偏随机游走参数。SLAM超过 `0.50 s` 未更新或协方差无效时，`reference_velocity_valid=false`。

传感器向量新增：`21=reference_vx`、`22=reference_wz`、`23=reference_valid`。确认打滑且参考地速可信时，Simulink按左右侧实时计算：

```text
Vref,L = Vref - B*Wref/2
Vref,R = Vref + B*Wref/2
alphaL = min(|Vref,L| / |r*omegaL|, 1)
alphaR = min(|Vref,R| / |r*omegaR|, 1)
```

只有参考速度与请求方向一致、且 `|reference_vx|>0.03 m/s` 时才启用连续比例；否则使用固定分级安全后备。最终左右速度还经过陀螺仪偏航修正以及 `0.55 m/s²`、`1.20 rad/s²` 变化率限制。

`measurement_robot_adaptive_compensation_trace.csv` 同时记录请求速度、SLAM+IMU参考速度、安全速度和电机模型实际速度，用于后续A/B精度统计。直管段激光SLAM存在纵向可观测性退化，因此可信门控是必须的；不能把短时接近零或反向的SLAM速度直接当成真实高滑移率。

Gazebo 世界按任务管道建立：长直道、45° 坡道、坡后黄色低摩擦区、左右错列红色路障，以及与打滑区垂直的后续通道。碰撞路面已按 `pipe2.stl` 的内部底板对齐：低段顶面约 `z=0.005 m`，45°坡面从 `(x=1.600,z=0.005)` 延伸到 `(x=2.730,z=1.135)`，坡后内底面约 `z=1.134906 m`，车辆不再位于管道外壁顶部。实车模型底盘离地间隙很小，回归测试证明原 20 mm 和 4 mm 路障都会造成物理卡停，最终路障高度为 `2 mm`；低摩擦地面及左右错列方式保持不变。`slip_sensor_bridge.py` 中原有轮速空转增益代码已保留为注释，当前传给控制器的四轮编码器增益均为 `1.0`；检测器本身不读取区域坐标，只读取编码器、IMU、磁力计和里程计传感器量。

独立建图入口为 `ros2 launch measurement_robot_sim mapping_slam.launch.py`。它使用正常摩擦、无人工凸起的建图World，并关闭磁吸节点、打滑检测节点和自适应补偿。`run_ros2_simulink_mapping_bridge.m` 启动队友原始的Simulink ROS2四轮PI控制链，只将键盘输入适配到 `/cmd_vel_request`；打滑实验模型仍由 `run_ros2_simulink_slip_bridge.m` 单独启动。建图扫描通过IMU门控 `/mapping/scan`：平地和稳定45度坡面参与展开式二维建图，坡脚/坡顶的俯仰过渡扫描被拒绝。算法测试仍使用原 `sim_slam.launch.py`，两种模式互不覆盖。

EKF对比入口为 `mapping_ekf_slam.launch.py` 与
`mapping_ekf_cartographer.launch.py`。两者均融合四轮编码器速度和IMU，并在IMU确认
离开坡道后融合一次已知坡顶 `x/y/yaw` 锚点；前者继续使用 `slam_toolbox`，后者使用
对里程计赋予较高纵向权重的Cartographer 2D。

## 4. 启动步骤

Ubuntu 第一次构建：

```bash
mkdir -p ~/measurement_robot_ws/src
cp -r measurement_robot_sim ~/measurement_robot_ws/src/
cd ~/measurement_robot_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select measurement_robot_sim --symlink-install
source install/setup.bash
```

Ubuntu 启动 Gazebo、RViz、SLAM：

```bash
~/measurement_robot_ws/src/measurement_robot_sim/scripts/start_sim_slam.sh
```

Windows MATLAB 当前文件夹切到本目录，然后启动最终模型：

```matlab
run('run_ros2_simulink_slip_bridge.m')
```

Ubuntu 另开终端手动控制：

```bash
~/measurement_robot_ws/src/measurement_robot_sim/scripts/start_teleop.sh
```

快速复现实验区（不启动 GUI、SLAM、RViz）：

```bash
GUI=false START_SLAM=false START_RVIZ=false \
~/measurement_robot_ws/src/measurement_robot_sim/scripts/start_sim_slam.sh \
spawn_x:=2.90 spawn_y:=0.10 spawn_z:=1.22
```

再运行：

```bash
source /opt/ros/humble/setup.bash
source ~/measurement_robot_ws/install/setup.bash
ROS_DOMAIN_ID=25 python3 \
~/measurement_robot_ws/src/measurement_robot_sim/scripts/test_motion.py \
0.18 0.0 30 /cmd_vel_request
```

两台机器均使用 `ROS_DOMAIN_ID=25`，虚拟机网络需要允许 Windows 与 Ubuntu 双向 UDP/DDS 通信。

## 5. 2026-08-09 最终联合验证

最终测试在单一干净 Gazebo 实例中运行，Simulink、ROS2 传感器桥和状态记录器端点均为 1 对 1。

| 指标 | 结果 |
|---|---:|
| 样本数 | 2924 |
| 最大打滑状态 | 2（确认） |
| 综合残差峰值 | 0.697464 |
| 最小速度补偿系数 | 0.55 |
| 运动样本数 | 227 |
| 运动期间融合有效样本 | 154 |
| 安全速度到电机实际速度RMSE | `0.002053 m/s` |
| 最大横向里程计偏移 | `0.10067 m` |
| ROS2确认事件数 | 3 |
| 确认事件位置 | `(0.4029,-0.0017)`、`(0.5768,0.0196)`、`(0.8256,0.0808)` m |

最新全量验证使用 `VX=0.12 m/s` 穿越路障与低附着区；文件位于 `simulation_results/full_validation_20260809/`，包括原始trace、事件CSV、Gazebo启动日志、统计CSV和 `full_validation_summary.png`。激光雷达实测发布频率约 `9.89 Hz`，ROS2包、Python脚本、Xacro和三个Simulink模型均重新构建通过。

### 补偿精度的解释

当前联合试验证明了补偿链路确实执行：确认打滑后全局速度系数由 `1.00` 降为 `0.55`，并根据左右残差对受影响侧额外降速。这个 `0.55` 是确定的控制器目标系数，不等于“路径恢复精度 55%”。

采用实际车模参数（轮距 `150 mm`、轴距 `100 mm`、轮半径 `33 mm`、质量 `0.753509 kg`）重新运行纯 Simulink 多工况速度环验证：直行 `VX` RMSE 为 `0.025946 m/s`；常规转弯的 `VX/WZ` RMSE 分别为 `0.026463 m/s` 和 `0.032974 rad/s`；高速转弯分别为 `0.068098 m/s` 和 `0.090086 rad/s`。典型直行调节时间 `0.14 s`，各工况最终稳态误差接近数值零。最新 Gazebo 实车路线结果见 [REAL_VEHICLE_INTEGRATION_20260810.md](REAL_VEHICLE_INTEGRATION_20260810.md)。

以上数值表示电机速度执行层精度。现有 ROS2 trace 没有在同一实验中同时记录“关闭补偿”和“开启补偿”的真实偏航误差、横向偏移、通过时间和轮胎滑移率，因此尚不能给出可信的路径补偿提高百分比。要评估补偿效果，应在同一初始位姿和同一打滑区各运行多次 A/B 对照，并统计 `VX/WZ` 跟踪 RMSE、最大航向误差、最大横向偏移、滑移持续时间和通过成功率。

新增融合版本的诊断日志位于 `simulation_results/adaptive_fusion_20260809/`。第二轮跨机运行实际产生了 `0.3827、0.4498、0.7330、0.1812` 等连续补偿系数，证明实时比例通路已执行；同时也发现直管SLAM短时速度退化会导致过小系数。最终模型已加入方向一致和 `0.03 m/s` 可信门控，退化时回到固定安全后备。第三轮门控测试未出现错误降速，但该轮残差流没有再次触发打滑状态，因此不能把它当作自适应补偿精度验收；仍需完成可重复A/B试验。

## 6. 其他结果与限制

- `simulation_results/robot_motion.gif`：纯 Simulink 实际速度轨迹动画。
- `simulation_results/target_vs_actual_velocity.png`、`four_wheel_speed_tracking.png`：目标/实际速度和四轮跟踪。
- `pipe2.stp`、`pipe2.igs`：原始管道 CAD；ROS2 包内 `meshes/pipe2.stl` 为 Gazebo 可视网格。
- M3508+C620 电机传函仍是资料等效模型；获得实车阶跃数据后应重新辨识。车体网格、质量与惯量已改用本次 SolidWorks 导出值，但 `150 mm` 轮距是为满足任务书外宽限制所做的仿真装配调整。
- V2已包含静态地图定位和Nav2兼容的约束导航动作服务器；当前路线针对单层狭窄管道和T型分支设计，不是任意开放场景的通用局部规划器。
