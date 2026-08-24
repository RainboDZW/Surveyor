# measurement_robot_sim

Ubuntu 22.04 / ROS2 Humble 仿真包。包含四轮差速 URDF、Gazebo 管道世界、2D 激光雷达、IMU、轮编码器、磁力计模拟、SLAM配置、SLAM+IMU地速融合、编码器残差打滑桥、实时补偿日志、事件记录与RViz标记。

## V2推荐工作流

首次部署建议安装：

```bash
sudo apt update
sudo apt install \
  ros-humble-gazebo-ros-pkgs \
  ros-humble-robot-localization \
  ros-humble-cartographer-ros \
  ros-humble-nav2-bringup \
  ros-humble-nav2-map-server \
  ros-humble-nav2-amcl \
  ros-humble-teleop-twist-keyboard \
  ros-humble-grid-map-rviz-plugin
```

以下命令均以仓库实际位置为准：

```bash
cd /home/lemonq/Robotic/Surveyor-teammate-fe8b19f
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
export ROS_DOMAIN_ID=25
```

### 1. 完整建图

终端1启动干净场地、EKF、Cartographer、坡道状态机、持久地图和RViz：

```bash
cd /home/lemonq/Robotic/Surveyor-teammate-fe8b19f/ros2_deployment
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=25

ros2 launch measurement_robot_sim mapping_ekf_cartographer.launch.py
```

终端2启动原始Simulink四轮控制链。该模型只做底盘速度执行，不启用打滑补偿：

```bash
cd /home/lemonq/Robotic/Surveyor-teammate-fe8b19f
matlab -sd /home/lemonq/Robotic/Surveyor-teammate-fe8b19f \
  -r "run('run_ros2_simulink_mapping_bridge.m')"
```

终端3用键盘低速控制建图：

```bash
source /opt/ros/humble/setup.bash
source /home/lemonq/Robotic/Surveyor-teammate-fe8b19f/ros2_deployment/install/setup.bash
export ROS_DOMAIN_ID=25

ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -r cmd_vel:=/cmd_vel_request \
  -p speed:=0.08 \
  -p turn:=0.30
```

建图时应人工保持车体位于管道中心；直道仅前进，T型中心停车后原地转向。坡道状态可用
以下命令观察：

```bash
ros2 topic echo /slope/state
```

状态为 `0=坡前平地、1=进入坡道、2=坡道中、3=离开坡道、4=坡顶平地`。

### 2. 保存地图

保持建图Launch运行，在仓库根目录执行：

```bash
cd /home/lemonq/Robotic/Surveyor-teammate-fe8b19f
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=25

mkdir -p ros2_deployment/maps
ros2 run nav2_map_server map_saver_cli \
  -f "$(pwd)/ros2_deployment/maps/pipe_complete_02m" \
  -t /map_persistent \
  --ros-args -p use_sim_time:=true
```

必须同时得到 `.pgm` 和 `.yaml`。当前导航默认使用人工检查后的：

```text
ros2_deployment/maps/pipe_complete_02m_manual_v1.yaml
ros2_deployment/maps/pipe_complete_02m_manual_v1.pgm
```

修改PGM时保持图像尺寸、灰度语义、YAML分辨率 `0.02 m/cell` 和
`origin=[-0.72,-0.6,0]` 不变。白色为空闲、黑色为占据、灰色为未知。

### 3. 从起点完整导航

确认旧Gazebo已经关闭，然后启动：

```bash
cd /home/lemonq/Robotic/Surveyor-teammate-fe8b19f
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=25
export GAZEBO_MODEL_DATABASE_URI=""
export GAZEBO_MODEL_PATH=/usr/share/gazebo-11/models

ros2 launch measurement_robot_sim navigation_pipe_constrained.launch.py
```

另一个终端确认Simulink在线：

```bash
ros2 node list | grep four_wheel
```

若无输出，按建图步骤启动 `run_ros2_simulink_mapping_bridge.m`。随后发送上侧分支末端航点：

```bash
source /opt/ros/humble/setup.bash
source /home/lemonq/Robotic/Surveyor-teammate-fe8b19f/install/setup.bash
export ROS_DOMAIN_ID=25

ros2 action send_goal /navigate_to_pose \
  nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 18.76, y: 0.96, z: 0.0}, orientation: {z: 0.7071068, w: 0.7071068}}}}" \
  --feedback
```

成功时终端最后出现：

```text
Constrained navigation goal succeeded
Goal finished with status: SUCCEEDED
```

### 4. 坡顶与T型专项测试

跳过长直道和坡道，把机器人出生在坡顶：

```bash
ros2 launch measurement_robot_sim navigation_pipe_constrained.launch.py \
  spawn_x:=3.35 spawn_y:=0.10 spawn_z:=1.21 \
  initial_pose_x:=17.85 initial_pose_y:=0.0 initial_pose_yaw:=0.0
```

然后发送与完整导航相同的目标。该模式只用于快速标定，不能代替从起点完整验收。

### 5. 当前定位与约束导航设计

TF职责为：

```text
map -- AMCL + 坡顶地图锚点 --> odom -- EKF(编码器+IMU) --> base_footprint
```

- 坡道扫描被门控时，EKF连续推算局部里程计；
- IMU确认离开坡道后，`crest_amcl_relocalizer.py` 暂停机器人并向AMCL发布地图坐标
  `(17.23,0,0)`，不直接重置连续EKF；
- 主直道只允许线速度，不允许随意修正角速度；
- 进入T型附近后使用前向激光减速，前墙约 `0.19 m` 时确定物理转弯点；
- 原地转向采用经验补偿：左转 `94°`、右转 `-94°`；
- 第二段使用激光触发时检测到的实际 `x` 作为分支中心，不强迫车辆回到旧硬编码坐标；
- 激光超过 `0.5 s` 未更新或动作中止时持续发送零速度，防止Simulink保持旧命令。

核心参数位于 `config/pipe_route.yaml`。当前地图T型自由区域中心约为
`x=18.76 m`，但实测AMCL/激光触发位置可能约为 `18.80 m`，因此第二段中心必须动态保存。

### 6. 常见问题

- 机器人一启动就在T型末端：连接到了旧的无GUI `gzserver`；关闭所有旧Gazebo后重启。
- 路径正确但底盘不动：检查 `ros2 node list | grep four_wheel`，通常是Simulink未运行。
- 动作中止后仍前进：只能使用V2导航节点；其速度看门狗会以10 Hz持续覆盖零速度。
- RViz出现GLSL sampler错误：通常是OpenGL显示警告，不是导航失败原因。
- RViz启动初期丢弃旧时间戳激光：等待TF缓存建立；持续发生时检查是否重置过Gazebo时间。
- T型停车：查看启动终端中的 `STRAIGHT stopped`、`JUNCTION` 或
  `TURN_IN_PLACE` 日志，不要只看RViz的 `aborted`。
- 参数修改后无变化：必须重新 `colcon build --symlink-install` 并完全重启旧Launch。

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

## 干净建图模式

```bash
ros2 launch measurement_robot_sim mapping_slam.launch.py
```

该模式使用独立的 `pipe_environment_mapping.world`：高段路面采用当前稳定的
各向同性接触参数，黄色打滑区及左右错列红色障碍只保留视觉标识，不包含碰撞、
低摩擦或编码器打滑；且默认不启动C++控制器及打滑检测节点。运行 `run_ros2_simulink_mapping_bridge.m`
使用队友原始的Simulink四轮PI控制链（无打滑/偏航补偿），只把键盘输入适配为
`/cmd_vel_request`；建图World不再制造物理或编码器打滑。

视觉标识沿用队友原来的平面位置；黄色区靠T型的一端收短 `0.05 m`，当前尺寸
`1.39 x 0.18 m`、厚度仅
`0.4 mm`，顶部为 `z=1.135306 m`；两块红色标记尺寸均为
`0.080 x 0.050 x 0.002 m`，顶部分别位于 `z=1.136906 m`。这些元素全部是
`<visual>`，不会影响小车动力学、激光碰撞或导航结果。

二维雷达经 `slope_scan_filter.py` 发布到 `/mapping/scan`。现有编码器里程计和
固定 `base_footprint/lidar_link` TF构成展开后的二维路线坐标；IMU判定车体稳定在
平地或45度坡面时允许扫描，在坡脚与坡顶俯仰快速变化期间暂停扫描，避免把坡面、
顶板误投影进二维地图。原始 `/scan` 保留用于诊断，`/mapping/scan_valid` 表示当前
扫描是否进入SLAM。

原 `sim_slam.launch.py` 和 `pipe_environment.world` 仍用于低摩擦、凸起及防滑算法
回归测试，不受建图模式影响。建图模式默认等待Simulink发布
`/simulink/cmd_vel_actual`；不要同时启动C++控制器。

仅测试红色物块时使用 `pipe_environment_red_bump_test.world`。它与干净场地相同，
黄色区域仍只有视觉显示；两块红色物块恢复 `2 mm` 碰撞体。为使短距离接触中的
物理打滑可见，专项World当前将红块摩擦设为 `mu=mu2=0.25`，接触刚度仍为
`kp=800000`、`kd=15`。该World不注入编码器打滑，便于
单独观察车轮越过错列物块时的碰撞、姿态和轮地运动。

专项测试入口会将机器人放在第一块物块前方，并关闭SLAM、磁吸、打滑检测和
Gazebo车轮附加打滑：

```bash
ros2 launch measurement_robot_sim red_bump_test.launch.py
```

随后启动 `run_ros2_simulink_mapping_bridge.m`，再向 `/cmd_vel_request` 给低速直行
指令即可。不要同时运行C++控制器或导航节点。

建图运动由操作者使用键盘发布 `/cmd_vel_request`，便于根据管壁距离实时修正航向；
建图Launch不会自动驱动车辆。扫描门控只决定激光是否进入SLAM，不参与转向控制。

## EKF双算法对比

首次使用需安装EKF运行包：

```bash
sudo apt install ros-humble-robot-localization
```

两种入口共用同一条定位前端：Gazebo四轮编码器发布
`/wheel/odom_raw`，IMU发布 `/imu/data_raw`，`robot_localization` EKF融合后发布
`/odometry/filtered` 和 `odom -> base_footprint`。Gazebo原始编码器插件不再发布TF，
因此不会与EKF冲突。

```bash
# 方案A：EKF + slam_toolbox
ros2 launch measurement_robot_sim mapping_ekf_slam.launch.py

# 方案B：EKF + Cartographer 2D
ros2 launch measurement_robot_sim mapping_ekf_cartographer.launch.py
```

方案B的 `mapping-v1-stable-dynamics` 基线已经在45度坡道实测通过。该入口保持
两组车轮插件参数均为 `wheel_separation=0.15 m`、`wheel_diameter=0.066 m`，
车轮接触使用 `mu1=3.0`、`mu2=2.0`，不显式设置 `fdir1` 与 `slip2`，并关闭
坡道磁吸节点。不要恢复队友原文件中第二轮组意外落入Gazebo默认尺寸的行为；该行为
是配置缺项，不属于本基线。修改这些参数后必须重启仿真，因为接触参数在模型生成时
载入。

`slope_state_anchor.py` 根据IMU发布 `/slope/state`：0平地、1进入坡道、2稳定坡道、
3离开坡道、4坡顶平地。首次确认状态4时，它向 `/slope/anchor_pose` 发布低协方差
坡顶锚点，EKF只融合 `x/y/yaw`。默认出生点为 `x=-14.5`，坡顶世界坐标约为
`x=2.73`，所以默认局部锚点为 `17.23 m`。改变出生点时必须同步覆盖：

```bash
ros2 launch measurement_robot_sim mapping_ekf_slam.launch.py \
  spawn_x:=-1.0 anchor_x:=3.73
```

若只想比较算法而不启用坡顶校准，增加 `enable_anchor:=false`。

Cartographer完整建图结束后，先停止轨迹优化并保存可继续处理的状态文件，再保存
Nav2使用的二维占据栅格。保持建图Launch运行，在另一个终端执行：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

mkdir -p maps
ros2 service call /finish_trajectory \
  cartographer_ros_msgs/srv/FinishTrajectory "{trajectory_id: 0}"
ros2 service call /write_state \
  cartographer_ros_msgs/srv/WriteState \
  "{filename: '$(pwd)/maps/pipe_complete.pbstream', include_unfinished_submaps: true}"
ros2 run nav2_map_server map_saver_cli -f "$(pwd)/maps/pipe_complete" \
  -t /map_persistent --ros-args -p use_sim_time:=true
```

最终应得到 `pipe_complete.pbstream`、`pipe_complete.yaml` 和
`pipe_complete.pgm`。确认文件生成后再用 `Ctrl+C` 关闭仿真。

## 2.5D先验高程原型

`mapping_ekf_cartographer.launch.py` 默认同时启动 `terrain_elevation_map`。
节点根据建图World的已知几何生成分辨率为 `0.01 m` 的多层
`/terrain/elevation_map`，图层包括 `elevation`、`elevation_variance`、
`slope`、`occupancy`、`traversability`、`map_source` 和 `ramp_id`。
RViz中的 `2.5D Terrain Prior` 以高程显示表面、以坡度着色。

坡道状态机进入状态1后，节点对 `/wheel/odom_raw` 的坡面速度积分，并用IMU俯仰
校验已知45度坡面。实时诊断话题如下：

```text
/terrain/ramp_progress   0到1的坡面进度
/terrain/model_height    相对低段地面的模型高程
/terrain/pitch_residual  实测绝对俯仰减模型坡度
/terrain/progress_valid  IMU、轮速和状态是否均有效
/terrain/model_pose      RViz中的坡面进度箭头
/terrain/diagnostics     [state, constrained_progress, surface_distance, x, z,
                          pitch, expected_pitch, residual, encoder_progress,
                          pitch_consistent, raw_encoder_progress]
```

首轮实测中，原始轮速进度 `0.965` 对应场地几何进度约 `0.857`，因此坡道里程默认
乘以 `0.89` 标定系数。编码器进度在 `ON_RAMP` 状态最多报告95%，不能单独触发坡顶完成；只有IMU确认
`LEVEL_AFTER` 后约束进度才变为100%。若坡顶停车后再次进入明显坡度，状态机会发布
`/slope/rollback_event` 并回到 `ON_RAMP`，供后续坡道保持/制动逻辑处理。

Cartographer默认采用分段轨迹：进入坡道时完成低段轨迹并停止插入倾斜的二维扫描，
坡顶稳定后以已知坡顶 `(anchor_x, anchor_y, anchor_yaw)` 为初始位姿启动新轨迹。
这避免了丢弃扫描造成的传感器队列时间滞留，也避免坡道扫描把墙面错误投影到水平地图。
`/mapping/trajectory_paused=true` 表示当前正穿越坡道。必要时可通过
`segment_ramp_trajectory:=false` 关闭此行为。

由于狭长直道和T型分支具有大量重复激光特征，配置中将普通及全局自动回环采样降至
`1e-6`，并使用 `0.5 m` 搜索距离及 `0.95/0.99` 匹配阈值；
否则T型末端转弯可能被错误匹配到起点，并在全局优化后把地图末端拉回原点。局部扫描
匹配、EKF里程计约束和坡顶锚点仍然保持启用。

直道低速建图时，Cartographer运动过滤器使用 `0.5 s / 0.03 m / 0.5 deg`，避免
默认 `5 s / 0.20 m / 1 deg` 丢弃绝大多数直线扫描。概率栅格的命中/空闲更新分别为
`0.70/0.49`。较强的命中让墙面立即明确，较弱的空闲更新避免轻微位姿误差将已经建立的
黑色墙面重新擦除。

`persistent_occupancy_map.py` 默认订阅 `/map` 并发布 `/map_persistent`。它保留历次
地图的联合边界，允许未知变为空闲、空闲变为占据，但禁止已确认的占据单元退回空闲
或未知。节点还根据坡顶锚点和 `1.13 m` 水平坡长，将坡道中心 `0.16 m` 宽的通道
强制标记为可通行，并在两端各延伸 `0.12 m` 与上下平地连接。Cartographer内部子地图
及输出占据栅格均使用 `0.02 m` 分辨率。RViz默认显示该话题；原始 `/map` 仍保留
用于对比。保存Nav2地图时应使用：

```bash
ros2 run nav2_map_server map_saver_cli -f "$(pwd)/maps/pipe_complete" \
  -t /map_persistent --ros-args -p use_sim_time:=true
```

该原型只旁路观测，不修改Cartographer、EKF、MATLAB或Gazebo控制链。若需要临时
关闭，启动时增加 `start_terrain_map:=false`。

测试区域快速启动：

```bash
GUI=false START_SLAM=false START_RVIZ=false \
~/measurement_robot_ws/src/measurement_robot_sim/scripts/start_sim_slam.sh \
spawn_x:=2.90 spawn_y:=0.10 spawn_z:=1.22
```
