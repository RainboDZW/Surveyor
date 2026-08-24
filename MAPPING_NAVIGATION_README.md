# 管道机器人建图与导航工作总结

本文总结 Mapping & Navigation V2 从场地配置、建图、地图处理、定位到自主导航的完整工作，记录采用的算法、关键问题、解决方法、验证结果和复现命令。对应代码版本：

```text
branch: mapping-navigation-v2
tag:    mapping-navigation-v2
commit: 916f8d4
```

## 1. 项目目标与场景特点

任务要求机器人在约20 m狭长管道内自主行驶，经过斜坡抵达T型转弯点，原地转向后继续约1 m到达人工设定航点。最终系统需要支持：

- 使用二维激光雷达建立管道占据栅格地图；
- 使用轮编码器、IMU和激光地图完成定位；
- 手动设定航点并自主到达管道末端；
- 后续统计第一段、第二段及总导航距离；
- 在窄管中禁止任意转向，只在T型中心原地旋转。

该场景并非普通平面Nav2环境，主要困难是：

1. 管道宽度接近车宽，微小横向误差就可能碰墙；
2. 长直道两侧墙面高度重复，激光对纵向位置的约束很弱；
3. 机器人经过斜坡时车体俯仰，二维雷达不再扫描同一水平面；
4. 轮式里程计测得坡面距离，不等于地图中的水平投影距离；
5. T型区域与起点可能产生相似激光特征，引发错误回环；
6. 四轮滑移转向需要侧向滑动，摩擦参数和转向补偿直接影响结果。

## 2. 最终系统架构

### 2.1 数据与控制链

```text
人工航点 /navigate_to_pose
          |
          v
pipe_constrained_navigator
  直道直行 + T型激光停车 + 原地转向 + 分支直行
          |
          v
/cmd_vel_request
          |
          v
MATLAB/Simulink 四轮PI与电机模型
          |
          v
/simulink/cmd_vel_actual
          |
          v
Gazebo四轮底盘
```

导航使用队友原始的四轮Simulink控制链，不启用打滑补偿，以减少建图与验收阶段的额外控制变量。

### 2.2 定位TF职责

```text
map -- AMCL/Cartographer及地图锚点 --> odom
odom -- EKF(轮编码器 + IMU) -------> base_footprint
base_footprint ---------------------> lidar_link / imu_link
```

- `odom -> base_footprint` 必须连续，由EKF维护；
- `map -> odom` 表示全局地图修正，由建图算法或AMCL维护；
- 坡顶绝对位置修正不能直接写入连续EKF，否则会与AMCL产生冲突。

### 2.3 主要节点与话题

| 节点/话题 | 作用 |
|---|---|
| `/wheel/odom_raw` | Gazebo四轮编码器里程计 |
| `/imu/data_raw` | IMU姿态和角速度 |
| `ekf_filter_node` | 编码器与IMU融合，输出连续里程计和TF |
| `/scan` | 原始二维激光，导航避障和T型前墙检测 |
| `/mapping/scan` | 经坡度门控后进入SLAM/AMCL的激光 |
| `slope_state_anchor.py` | IMU坡道状态机与坡顶事件 |
| `crest_amcl_relocalizer.py` | 坡顶向AMCL发布地图坐标重定位 |
| `persistent_occupancy_map.py` | 保留已确认墙体并打通坡道通道 |
| `pipe_constrained_navigator.py` | Nav2兼容的受约束导航动作服务器 |
| `/cmd_vel_request` | 导航/键盘给Simulink的速度请求 |
| `/simulink/cmd_vel_actual` | Simulink电机模型返回Gazebo的实际速度 |

## 3. 场地与机器人动力学工作

### 3.1 URDF和四轮插件校准

最终使用实际小车网格和参数：

- 车体长度约 `0.166 m`；
- 轮半径 `0.033 m`，轮径 `0.066 m`；
- 轮距调整为 `0.150 m`；
- 四轮差速插件配置两组相同的轮距和轮径。

队友旧配置只有一组轮距/轮径，第二组轮子会落入Gazebo默认参数，造成直线偏航和转向异常。修复后四个轮子的运动学参数一致。

### 3.2 建图场地简化

为获得稳定地图，建立独立的 `pipe_environment_mapping.world`：

- 关闭人工编码器打滑；
- 移除凸起障碍的碰撞，只恢复黄色区域和红色障碍物的视觉标识；
- 关闭磁吸节点；
- 保留已验证的车轮纵向抓地力；
- 高层和T型地面使用各向同性摩擦，不设置世界坐标固定 `fdir1`；
- 修正T型末端碰撞、开口和不可见空气墙；
- 保留原CAD视觉模型，碰撞体单独向管道外侧加厚，内侧通行尺寸不变。

黄色区域厚度为 `0.4 mm`，红色标记高度为 `2 mm`；三者都只有Gazebo视觉
几何，不带碰撞、摩擦或打滑属性，因此用于展示队友原实验区位置，但不影响建图和导航。

这种“建图模式”和“打滑算法实验模式”分离，避免为测试补偿算法设置的低摩擦、凸起和编码器扰动污染地图。

## 4. 建图算法与实现

### 4.1 EKF：轮式里程计与IMU融合

`robot_localization` EKF以50 Hz运行：

- 轮里程计融合 `vx、vy=0、wz`；
- `vy=0` 作为非完整运动约束；
- IMU融合 `roll、pitch、yaw` 和三个角速度；
- 不使用未标定的线加速度积分位置；
- `two_d_mode=false`，保留坡道上的真实俯仰。

IMU能判断斜坡状态和姿态，不能单独提供绝对 `x/y`。纵向位置在长直管和坡道中仍主要依赖编码器及已知几何约束。

### 4.2 Cartographer 2D

最终主要建图方案为 `EKF + Cartographer 2D`：

- Cartographer使用 `/mapping/scan`、`/imu/data_raw` 和 `/odometry/filtered`；
- EKF发布 `odom -> base_footprint`；
- Cartographer发布 `map -> odom`；
- 子地图和输出占据栅格分辨率为 `0.02 m`；
- 在线相关扫描匹配启用；
- 里程计对纵向预测赋予较高权重，激光主要修正横向和航向。

狭长直道低速行驶时，默认运动过滤器会丢弃大量扫描，导致红点贴墙但不生成稳定黑线。因此调整为：

```text
max_time_seconds   = 0.5
max_distance       = 0.03 m
max_angle          = 0.5 deg
hit_probability    = 0.70
miss_probability   = 0.49
```

提高命中概率让墙体更快成为占据单元，降低空闲更新强度避免轻微位姿变化擦除已经建立的墙。

### 4.3 坡道二维激光门控

二维激光随车体一起俯仰。如果将坡脚、坡顶和坡面过渡扫描直接投影到平面，会把墙、顶板和车体错误画入地图。

`slope_scan_filter.py` 根据IMU计算：

- roll；
- pitch；
- pitch角速度；
- 姿态稳定持续时间。

只有水平姿态稳定时才将 `/scan` 转发为 `/mapping/scan`。当前坡道上的扫描默认不进入二维地图，坡道位置由EKF和先验几何推进，坡顶恢复水平后重新启用激光。

### 4.4 坡道状态机与锚点

状态机为：

```text
0 LEVEL_BEFORE
  -> 1 ENTERING_RAMP
  -> 2 ON_RAMP
  -> 3 LEAVING_RAMP
  -> 4 LEVEL_AFTER
```

主要阈值包括进入坡道、稳定大坡度、离开坡道、恢复水平和俯仰角速度。只有IMU确认到达状态4，才认为机器人真正到达坡顶。

已知坡顶地图坐标约为：

```text
x = 17.23 m
y = 0.00 m
yaw = 0 rad
```

建图阶段可用分段Cartographer轨迹和已知坡顶姿态重新开始高层轨迹；导航阶段使用AMCL地图锚点，保持局部EKF连续。

### 4.5 抑制错误回环

长管道存在大量重复平行墙特征。实测到达T型末端转弯时，Cartographer曾将末端错误匹配到起点，地图整体突然回到原点。

解决办法：

- 保留局部扫描匹配和EKF里程计；
- 自动局部/全局回环采样比降至 `1e-6`；
- 最大约束搜索距离限制为 `0.5 m`；
- 普通和全局匹配阈值提高到 `0.95/0.99`。

这里不用字面上的0采样率，因为Cartographer会持续打印 `FixedRatioSampler is dropping all data` 警告。

### 4.6 持久占据地图

Cartographer的概率更新可能把较早扫描到的黑色墙体重新变成空闲或未知。管道很长时，前段墙面会随着机器人前进逐渐消失。

`persistent_occupancy_map.py` 发布 `/map_persistent`：

- 允许未知变为空闲；
- 允许空闲变为占据；
- 禁止已确认占据单元退回空闲或未知；
- 保留历次地图的联合边界；
- 按已知坡道几何强制打通坡道中心通道。

保存地图必须选择 `/map_persistent`，而不是易被擦除的原始 `/map`。

### 4.7 2.5D高程先验

二维占据图负责Nav2平面可通行性，同时使用 `grid_map` 建立先验高程图层：

| 图层 | 内容 |
|---|---|
| `elevation` | 地面高度 |
| `elevation_variance` | 高程置信度 |
| `slope` | 局部坡度 |
| `occupancy` | 二维障碍信息 |
| `traversability` | 可通行程度 |
| `map_source` | 平地、坡道先验或传感器来源 |
| `ramp_id` | 坡道编号 |

高程由已知场地模型生成，编码器估计坡面进度，IMU校验实际坡度。没有对IMU加速度进行长期二次积分，以避免高度误差快速发散。

## 5. 地图处理工作

### 5.1 地图保存

最终栅格从 `/map_persistent` 保存，得到PGM和YAML。另保存Cartographer的
`.pbstream`，便于后续重新生成地图。

### 5.2 形态学去噪与人工修图

对地图尝试过先膨胀后腐蚀的闭运算，用于连接断裂墙体和去除小孔洞。自动处理后仍需检查狭窄通道是否被错误封死。

最终导航使用人工检查的地图：

```text
ros2_deployment/maps/pipe_complete_02m_manual_v1.pgm
ros2_deployment/maps/pipe_complete_02m_manual_v1.yaml
```

编辑规则：

- 白色：空闲；
- 黑色：占据；
- 灰色：未知；
- 保持图像尺寸、YAML分辨率和origin不变；
- 编辑完成后从XCF导出PGM，不能直接把XCF交给Nav2。

### 5.3 T型中心坐标标定

旧代码按Gazebo几何推导 `junction_x=18.93`，但在人工地图中该位置落在黑墙上。
按PGM像素、`0.02 m/cell` 和地图origin测得：

```text
T型竖向自由区：x约18.61～18.91 m
地图中心：      x约18.76 m
```

因此规划路径中心改为 `18.76 m`。实车到达路口时AMCL可能给出约 `18.80 m`，第二段不能再次强制回到18.76，而应保存激光触发时的实际定位坐标。

## 6. 静态地图定位

### 6.1 AMCL

导航阶段不再运行SLAM，而是加载手工修正地图并运行AMCL：

- 激光模型：likelihood field；
- 粒子数量：500～3000；
- 扫描话题：`/mapping/scan`；
- 初始位姿默认为 `(0,0,0)`；
- 坡顶专项测试可同时覆盖Gazebo出生点和AMCL初始位姿。

在直管内，AMCL能很好约束横向位置和yaw，但沿管道方向缺少独特特征，因此纵向仍近似由里程计主导。

### 6.2 坡顶AMCL重定位

早期实现把坡顶地图坐标作为 `odom` 帧伪测量直接送入EKF，同时AMCL仍维护
`map -> odom`，造成两套全局修正冲突，坡顶后点云与地图不一致。

最终方案：

1. IMU检测状态4；
2. 导航自动停车；
3. `crest_amcl_relocalizer.py` 向 `/initialpose` 连续发布坡顶地图位姿；
4. AMCL重新计算 `map -> odom`；
5. EKF的 `odom -> base_footprint` 保持连续；
6. 等待水平扫描重新稳定后恢复导航。

IMU只负责检测“坡道完成”，绝对位置来自已知坡顶先验，而不是IMU积分。

## 7. 狭窄管道约束导航

### 7.1 为什么不用通用局部规划器自由控制

管道宽度接近车宽，普通Nav2局部控制器会持续给小角速度修正轨迹，四轮滑移转向时可能触碰墙体。最终使用Nav2兼容的自定义
`NavigateToPose`动作服务器，按场地拓扑执行确定性动作：

```text
主直道：angular.z = 0，仅直行
T型中心：linear.x = 0，原地转向
分支段：保持理论分支yaw，仅直行
```

RViz仍能使用Nav2 Goal工具设置人工航点，并显示发布到 `/plan` 的分段路径。

### 7.2 T型激光触发

仅依靠地图 `x=18.76` 触发转弯会受到坡后纵向定位误差影响，可能撞墙后才转向。因此采用双条件：

1. 地图坐标只用于进入T型检测窗口（前0.5 m）；
2. 前向激光负责物理停车与转弯触发。

当前参数：

```text
前墙转弯距离：0.19 m
紧急停车距离：0.08 m
最后接近速度：最低0.03 m/s
原地角速度上限：0.15 rad/s
```

激光触发时保存当前AMCL `x`，作为第二段实际中心线。

### 7.3 4°转向补偿

四轮滑移转向受轮胎摩擦、惯性和控制延迟影响，理论90°可能欠转。最终加入可配置补偿：

```text
左转：+94°
右转：-94°
```

补偿只用于原地转向阶段。第二段仍以理论 `+90°/-90°` 为行驶方向，避免1 m直线段因持续4°偏差产生横向漂移。

### 7.4 失效安全停车

曾出现动作已经 `ABORTED`，但机器人继续前进。原因是导航节点只发送一次零速度，而Simulink保持上一条非零请求。

最终增加：

- 激光使用ROS传感器QoS；
- `/scan` 超过0.5 s未更新时禁止前进；
- 命令超过0.2 s未刷新时，以10 Hz持续发布零速度；
- 取消、异常、中止和节点退出均覆盖零速度。

## 8. 典型问题、原因与解决方法

| 问题 | 根因 | 最终处理 |
|---|---|---|
| Gazebo无响应 | CAD网格碰撞过重、资源下载或GUI问题 | 视觉网格与轻量碰撞体分离，关闭在线模型数据库 |
| 车体悬空/不能动 | 出生高度、碰撞体、轮参数或Simulink未运行 | 校准出生高度和碰撞代理，统一四轮参数，检查控制节点 |
| 直线持续偏航 | 两组轮距/轮径不一致或补偿模型干预 | 补齐两组插件参数，建图改用原始Simulink控制链 |
| 45°坡道爬不上/翻车 | 摩擦、离地间隙、碰撞坡折、姿态偏移 | 保留高纵向抓地，简化底盘碰撞，修改坡道过渡和建图场地 |
| 激光扫到车体 | 扫描面过低 | 调整雷达高度；保留稳定版本的其他过滤逻辑 |
| 坡道地图扭曲 | 二维雷达随车体俯仰，坡面距离当平面距离 | IMU门控过渡扫描，EKF推进，坡顶锚点和先验高程约束 |
| RViz机器人反复重置 | TF重复发布、EKF/SLAM职责冲突 | Gazebo不发布odom TF，EKF唯一维护odom->base |
| 红点贴墙但墙不变黑 | Cartographer默认运动过滤过强 | 提高扫描插入密度和hit概率 |
| 前段黑墙逐渐消失 | miss更新和长距离概率重建擦除占据 | `/map_persistent`单调保留已确认墙 |
| T型末端突然回原点 | 重复特征导致错误回环 | 极低回环采样、严格阈值和短搜索半径 |
| 地图中坡道断开 | 二维门控后缺少占据栅格连接 | 按已知坡道几何强制生成自由通道 |
| 路径画在黑墙上 | 旧T型坐标18.93与手工PGM不一致 | 按像素标定中心为18.76 |
| 撞墙才转弯 | 纵向AMCL/里程计误差 | 地图进入窗口 + 激光前墙物理触发 |
| 到路口后动作异常中止 | 经过名义x后负剩余距离生成负nanosec | 反馈Duration先钳制到非负并规范化 |
| 转弯后走一段停车 | 实际触发中心18.80与固定中心18.76相差超限 | 第二段使用激光触发时检测到的动态中心 |
| 动作中止仍前进 | Simulink保存旧速度 | 命令看门狗持续发布零速度 |
| 新启动仍在上次末端 | 连接到残留无GUI gzserver | 完全关闭旧Gazebo和Launch后重启 |
| RViz GLSL错误 | OpenGL材质/驱动显示问题 | 不作为导航失败判断依据，查看导航节点日志 |
| RViz丢弃旧时间戳激光 | Gazebo时间重置或TF缓存尚未建立 | 启动后等待稳定；运行中不要Reset仿真时间 |

## 9. 关键参数汇总

| 参数 | 当前值 |
|---|---:|
| 地图分辨率 | `0.02 m/cell` |
| 地图origin | `[-0.72,-0.6,0]` |
| 坡顶地图x | `17.23 m` |
| T型名义中心x | `18.76 m` |
| 上侧安全目标y | `0.96 m` |
| 下侧安全目标y | `-0.36 m` |
| 坡前/坡道速度 | `0.25 m/s` |
| 坡顶后速度 | `0.15 m/s` |
| 原地转向角速度 | `0.15 rad/s` |
| 前墙转弯触发 | `0.19 m` |
| 前墙紧急停车 | `0.08 m` |
| 转向补偿 | `4°` |
| 位置容差 | `0.025 m` |
| yaw容差 | `0.035 rad` |
| 横向误差保护 | `0.055 m` |
| 激光超时 | `0.50 s` |

## 10. 复现命令

### 10.1 构建

```bash
cd /home/lemonq/Robotic/Surveyor-teammate-fe8b19f
source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
export ROS_DOMAIN_ID=25
```

### 10.2 建图

```bash
ros2 launch measurement_robot_sim mapping_ekf_cartographer.launch.py
```

另启MATLAB控制：

```bash
matlab -sd /home/lemonq/Robotic/Surveyor-teammate-fe8b19f \
  -r "run('run_ros2_simulink_mapping_bridge.m')"
```

键盘控制：

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -r cmd_vel:=/cmd_vel_request -p speed:=0.08 -p turn:=0.30
```

保存地图：

```bash
mkdir -p ros2_deployment/maps
ros2 run nav2_map_server map_saver_cli \
  -f "$(pwd)/ros2_deployment/maps/pipe_complete_02m" \
  -t /map_persistent --ros-args -p use_sim_time:=true
```

### 10.3 从起点导航

```bash
export GAZEBO_MODEL_DATABASE_URI=""
export GAZEBO_MODEL_PATH=/usr/share/gazebo-11/models
ros2 launch measurement_robot_sim navigation_pipe_constrained.launch.py
```

发送上侧末端航点：

```bash
ros2 action send_goal /navigate_to_pose \
  nav2_msgs/action/NavigateToPose \
  "{pose: {header: {frame_id: map}, pose: {position: {x: 18.76, y: 0.96, z: 0.0}, orientation: {z: 0.7071068, w: 0.7071068}}}}" \
  --feedback
```

坡顶T型专项测试：

```bash
ros2 launch measurement_robot_sim navigation_pipe_constrained.launch.py \
  spawn_x:=3.35 spawn_y:=0.10 spawn_z:=1.21 \
  initial_pose_x:=17.85 initial_pose_y:=0.0 initial_pose_yaw:=0.0
```

## 11. 验证结果

T型专项实测最终日志：

```text
Junction center reached from lidar: front wall 0.158 m, map x=18.800
Using detected branch centre x=18.800 for second segment
Constrained navigation goal succeeded
Goal finished with status: SUCCEEDED
```

该次成功验证完成了直道接近、激光中心检测、原地左转、动态中心分支直行和末端停车。之后又将转弯触发从0.16 m提前到0.19 m，并加入4°经验转向补偿；完整从起点路线仍需作为最终验收工况重复测试并记录距离指标。

## 12. 当前限制与后续工作

1. 当前控制器是针对单一狭长主干和T型分支的确定性导航，不是通用开放环境规划器；
2. 坡顶坐标、T型坐标和坡道几何来自当前场地，换场地必须重新标定；
3. 长直道纵向激光可观测性仍弱，核心依赖里程计和坡顶/T型锚点；
4. 当前2.5D高程图主要用于观测和坡道约束，Nav2仍在二维占据图上规划；
5. 4°转向补偿是仿真实测经验值，实车需要重新标定；
6. 任务书要求的第一段约20 m、第二段约1 m距离展示尚需增加专用统计节点；
7. 建议后续记录地图轨迹距离、轮式里程计距离、理论距离、误差和误差率，并导出CSV。

## 13. 关键文件

| 文件 | 用途 |
|---|---|
| `ros2_deployment/measurement_robot_sim/launch/mapping_ekf_cartographer.launch.py` | 完整建图入口 |
| `ros2_deployment/measurement_robot_sim/launch/navigation_pipe_constrained.launch.py` | 静态地图导航入口 |
| `ros2_deployment/measurement_robot_sim/config/pipe_cartographer_2d.lua` | Cartographer参数 |
| `ros2_deployment/measurement_robot_sim/config/ekf_mapping.yaml` | 建图EKF及旧坡顶锚点配置 |
| `ros2_deployment/measurement_robot_sim/config/ekf_navigation.yaml` | 连续导航EKF配置 |
| `ros2_deployment/measurement_robot_sim/config/amcl_pipe_constrained.yaml` | AMCL参数 |
| `ros2_deployment/measurement_robot_sim/config/pipe_route.yaml` | 约束导航和安全参数 |
| `ros2_deployment/measurement_robot_sim/scripts/slope_scan_filter.py` | 坡道扫描门控 |
| `ros2_deployment/measurement_robot_sim/scripts/slope_state_anchor.py` | 坡道状态机 |
| `ros2_deployment/measurement_robot_sim/scripts/crest_amcl_relocalizer.py` | 坡顶AMCL重定位 |
| `ros2_deployment/measurement_robot_sim/scripts/persistent_occupancy_map.py` | 持久地图与坡道通道 |
| `ros2_deployment/measurement_robot_sim/scripts/pipe_constrained_navigator.py` | 直管/T型约束导航 |
| `ros2_deployment/maps/pipe_complete_02m_manual_v1.yaml` | 当前默认导航地图 |
