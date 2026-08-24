#include "slip_controller_core.h"
#include "slip_controller_core_initialize.h"
#include "slip_controller_core_terminate.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <functional>
#include <memory>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace
{

double clamp(double value, double lower, double upper)
{
  return std::min(std::max(value, lower), upper);
}

class MotorLoop
{
public:
  double step(
    double reference, double kp, double ki, double sample_time,
    double time_constant, double maximum_speed)
  {
    const double error = reference - delayed_speed_;
    const double raw_command = kp * error + integrator_;
    const double command = clamp(raw_command, -1.0, 1.0);
    const bool upper_clamped = raw_command >= 1.0 && error > 0.0;
    const bool lower_clamped = raw_command <= -1.0 && error < 0.0;
    if (!(upper_clamped || lower_clamped)) {
      integrator_ += ki * sample_time * error;
    }

    const double decay = std::exp(-sample_time / time_constant);
    motor_speed_ = decay * motor_speed_ + (1.0 - decay) * maximum_speed * command;
    motor_speed_ = clamp(motor_speed_, -maximum_speed, maximum_speed);

    const double output = delayed_speed_;
    delayed_speed_ = motor_speed_;
    return output;
  }

private:
  double integrator_{0.0};
  double motor_speed_{0.0};
  double delayed_speed_{0.0};
};

}  // namespace

class MeasurementRobotCppController : public rclcpp::Node
{
public:
  MeasurementRobotCppController()
  : Node("measurement_robot_cpp_controller")
  {
    wheel_radius_ = declare_parameter("wheel_radius", 0.033);
    track_width_ = declare_parameter("track_width", 0.150);
    control_period_ = declare_parameter("control_period", 0.005);
    sensor_period_ = declare_parameter("sensor_period", 0.010);
    kp_ = declare_parameter("motor_kp", 0.065);
    ki_ = declare_parameter("motor_ki", 1.0);
    motor_time_constant_ = declare_parameter("motor_time_constant", 0.08);
    motor_maximum_speed_ = declare_parameter("motor_maximum_speed", 50.47);
    command_timeout_ = declare_parameter("command_timeout", 0.50);
    enable_slip_compensation_ = declare_parameter("enable_slip_compensation", true);
    simulate_motor_model_ = declare_parameter("simulate_motor_model", true);

    const auto request_topic = declare_parameter("request_topic", "/cmd_vel_request");
    const auto sensor_topic = declare_parameter("sensor_topic", "/slip/sensor_vector");
    const auto safe_topic = declare_parameter("safe_topic", "/cmd_vel_safe");
    const auto actual_topic =
      declare_parameter("actual_topic", "/simulink/cmd_vel_actual");
    const auto status_topic = declare_parameter("status_topic", "/slip/status");

    request_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      request_topic, 10,
      [this](const geometry_msgs::msg::Twist::SharedPtr message) {
        request_vx_ = message->linear.x;
        request_wz_ = message->angular.z;
        last_command_time_ = now();
        have_command_ = true;
      });
    sensor_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      sensor_topic, 20,
      [this](const std_msgs::msg::Float64MultiArray::SharedPtr message) {
        if (message->data.size() < sensor_.size()) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Ignoring sensor vector with %zu values; expected at least 23",
            message->data.size());
          return;
        }
        std::copy_n(message->data.begin(), sensor_.size(), sensor_.begin());
        sensor_is_new_ = true;
      });

    safe_pub_ = create_publisher<geometry_msgs::msg::Twist>(safe_topic, 10);
    actual_pub_ = create_publisher<geometry_msgs::msg::Twist>(actual_topic, 10);
    status_pub_ = create_publisher<geometry_msgs::msg::Twist>(status_topic, 10);

    slip_controller_core_initialize();
    const auto period = std::chrono::duration<double>(control_period_);
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      std::bind(&MeasurementRobotCppController::step, this));

    RCLCPP_INFO(
      get_logger(),
      "MATLAB-Coder C++ controller started at %.1f Hz; slip compensation=%s",
      1.0 / control_period_, enable_slip_compensation_ ? "enabled" : "disabled");
  }

  ~MeasurementRobotCppController() override
  {
    slip_controller_core_terminate();
  }

private:
  void step()
  {
    double requested_vx = request_vx_;
    double requested_wz = request_wz_;
    if (!have_command_ || (now() - last_command_time_).seconds() > command_timeout_) {
      requested_vx = 0.0;
      requested_wz = 0.0;
    }

    double safe_vx = 0.0;
    double safe_wz = 0.0;
    double state = 0.0;
    double score = 0.0;
    double left_score = 0.0;
    double right_score = 0.0;
    double alpha = 1.0;
    double magnetic_valid = 0.0;
    double acceleration_residual = 0.0;
    double yaw_residual = 0.0;
    double pitch = 0.0;
    double on_slope = 0.0;

    slip_controller_core(
      requested_vx, requested_wz, sensor_.data(), sensor_is_new_, wheel_radius_,
      track_width_, control_period_, sensor_period_, &safe_vx, &safe_wz, &state,
      &score, &left_score, &right_score, &alpha, &magnetic_valid,
      &acceleration_residual, &yaw_residual, &pitch, &on_slope);
    sensor_is_new_ = false;

    if (!enable_slip_compensation_) {
      safe_vx = requested_vx;
      safe_wz = requested_wz;
      alpha = 1.0;
    }

    geometry_msgs::msg::Twist safe_message;
    safe_message.linear.x = safe_vx;
    safe_message.angular.z = safe_wz;
    safe_pub_->publish(safe_message);

    double actual_vx = safe_vx;
    double actual_wz = safe_wz;
    if (simulate_motor_model_) {
      const double left_reference =
        (safe_vx - 0.5 * track_width_ * safe_wz) / wheel_radius_;
      const double right_reference =
        (safe_vx + 0.5 * track_width_ * safe_wz) / wheel_radius_;
      const double left_front = motors_[0].step(
        left_reference, kp_, ki_, control_period_, motor_time_constant_,
        motor_maximum_speed_);
      const double left_rear = motors_[1].step(
        left_reference, kp_, ki_, control_period_, motor_time_constant_,
        motor_maximum_speed_);
      const double right_front = motors_[2].step(
        right_reference, kp_, ki_, control_period_, motor_time_constant_,
        motor_maximum_speed_);
      const double right_rear = motors_[3].step(
        right_reference, kp_, ki_, control_period_, motor_time_constant_,
        motor_maximum_speed_);
      const double left_speed = 0.5 * (left_front + left_rear);
      const double right_speed = 0.5 * (right_front + right_rear);
      actual_vx = 0.5 * wheel_radius_ * (left_speed + right_speed);
      actual_wz = wheel_radius_ * (right_speed - left_speed) / track_width_;
    }

    geometry_msgs::msg::Twist actual_message;
    actual_message.linear.x = actual_vx;
    actual_message.angular.z = actual_wz;
    actual_pub_->publish(actual_message);

    geometry_msgs::msg::Twist status_message;
    status_message.linear.x = state;
    status_message.linear.y = score;
    status_message.linear.z = alpha;
    status_message.angular.x = left_score;
    status_message.angular.y = right_score;
    status_message.angular.z = magnetic_valid;
    status_pub_->publish(status_message);
  }

  double wheel_radius_;
  double track_width_;
  double control_period_;
  double sensor_period_;
  double kp_;
  double ki_;
  double motor_time_constant_;
  double motor_maximum_speed_;
  double command_timeout_;
  bool enable_slip_compensation_;
  bool simulate_motor_model_;

  double request_vx_{0.0};
  double request_wz_{0.0};
  bool have_command_{false};
  rclcpp::Time last_command_time_{0, 0, RCL_ROS_TIME};
  std::array<double, 23> sensor_{};
  bool sensor_is_new_{false};
  std::array<MotorLoop, 4> motors_{};

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr request_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr sensor_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr safe_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr actual_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr status_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MeasurementRobotCppController>());
  rclcpp::shutdown();
  return 0;
}
