# MATLAB-Coder ROS 2 C++ controller

This package replaces the running Simulink bridge with a native ROS 2 node.
The detector/compensator under `src/generated` is generated from
`matlab_codegen/slip_controller_core.m` by MATLAB Coder R2024b. The ROS wrapper
keeps the existing topics and includes the four PI plus first-order motor
approximation used by the Simulink model.

Do not run this node and `four_wheel_pid_robot_ros2_slip.slx` simultaneously,
because both publish `/simulink/cmd_vel_actual` and `/slip/status`.

Build from `ros2_deployment`:

```bash
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select \
  measurement_robot_sim measurement_robot_cpp_controller
source install/setup.bash
```

Run with compensation enabled:

```bash
ros2 launch measurement_robot_cpp_controller controller.launch.py
```

For mapping, bypass compensation while retaining the motor approximation:

```bash
ros2 run measurement_robot_cpp_controller controller_node --ros-args \
  -p enable_slip_compensation:=false
```

Regenerate the algorithm after editing the MATLAB source:

```matlab
run('matlab_codegen/generate_slip_controller_cpp.m')
```

Generated files carry the MathWorks Academic License notice and are intended
for teaching, academic research, and degree-course requirements.
