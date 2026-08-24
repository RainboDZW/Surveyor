#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <grid_map_core/grid_map_core.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <grid_map_ros/grid_map_ros.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <std_msgs/msg/u_int8.hpp>

namespace
{
constexpr uint8_t kLevelBefore = 0;
constexpr uint8_t kEnteringRamp = 1;
constexpr uint8_t kOnRamp = 2;
constexpr uint8_t kLeavingRamp = 3;
constexpr uint8_t kLevelAfter = 4;

double pitchFromQuaternion(const geometry_msgs::msg::Quaternion & q)
{
  const double value = 2.0 * (q.w * q.y - q.z * q.x);
  return std::asin(std::clamp(value, -1.0, 1.0));
}
}  // namespace

class TerrainElevationMap : public rclcpp::Node
{
public:
  TerrainElevationMap()
  : Node("terrain_elevation_map"), map_({
        "elevation", "elevation_variance", "slope", "occupancy",
        "traversability", "map_source", "ramp_id"})
  {
    map_frame_ = declare_parameter<std::string>("map_frame", "map");
    origin_world_x_ = declare_parameter<double>("origin_world_x", -14.5);
    origin_world_y_ = declare_parameter<double>("origin_world_y", 0.10);
    resolution_ = declare_parameter<double>("resolution", 0.01);
    map_publish_period_ = declare_parameter<double>("map_publish_period", 2.0);
    ramp_encoder_scale_ = declare_parameter<double>("ramp_encoder_scale", 0.89);
    odom_topic_ = declare_parameter<std::string>("odom_topic", "/wheel/odom_raw");
    imu_topic_ = declare_parameter<std::string>("imu_topic", "/imu/data_raw");
    state_topic_ = declare_parameter<std::string>("state_topic", "/slope/state");

    buildPriorMap();

    const auto map_qos = rclcpp::QoS(1).reliable().transient_local();
    map_pub_ = create_publisher<grid_map_msgs::msg::GridMap>(
      "/terrain/elevation_map", map_qos);
    progress_pub_ = create_publisher<std_msgs::msg::Float32>("/terrain/ramp_progress", 10);
    height_pub_ = create_publisher<std_msgs::msg::Float32>("/terrain/model_height", 10);
    residual_pub_ = create_publisher<std_msgs::msg::Float32>("/terrain/pitch_residual", 10);
    valid_pub_ = create_publisher<std_msgs::msg::Bool>("/terrain/progress_valid", 10);
    pose_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("/terrain/model_pose", 10);
    diagnostic_pub_ = create_publisher<std_msgs::msg::Float32MultiArray>(
      "/terrain/diagnostics", 10);

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      imu_topic_, rclcpp::SensorDataQoS(),
      std::bind(&TerrainElevationMap::onImu, this, std::placeholders::_1));
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, 20,
      std::bind(&TerrainElevationMap::onOdom, this, std::placeholders::_1));
    state_sub_ = create_subscription<std_msgs::msg::UInt8>(
      state_topic_, 10,
      std::bind(&TerrainElevationMap::onState, this, std::placeholders::_1));

    map_timer_ = create_wall_timer(
      std::chrono::duration<double>(map_publish_period_),
      std::bind(&TerrainElevationMap::publishMap, this));
    diagnostic_timer_ = create_wall_timer(
      std::chrono::milliseconds(100),
      std::bind(&TerrainElevationMap::publishDiagnostics, this));

    publishMap();
    RCLCPP_INFO(
      get_logger(),
      "2.5D prior ready: ramp world (1.600, 0.005) -> (2.730, 1.134906), "
      "local x %.3f -> %.3f, resolution %.3f m",
      ramp_start_world_x_ - origin_world_x_, ramp_end_world_x_ - origin_world_x_, resolution_);
  }

private:
  void buildPriorMap()
  {
    const double min_local_x = course_min_world_x_ - origin_world_x_ - margin_;
    const double max_local_x = course_max_world_x_ - origin_world_x_ + margin_;
    const double min_local_y = course_min_world_y_ - origin_world_y_ - margin_;
    const double max_local_y = course_max_world_y_ - origin_world_y_ + margin_;
    const double length_x = max_local_x - min_local_x;
    const double length_y = max_local_y - min_local_y;
    const grid_map::Position center(
      0.5 * (min_local_x + max_local_x), 0.5 * (min_local_y + max_local_y));

    map_.setFrameId(map_frame_);
    map_.setGeometry(grid_map::Length(length_x, length_y), resolution_, center);
    map_.setBasicLayers({"elevation", "traversability"});
    const float nan = std::numeric_limits<float>::quiet_NaN();
    for (const auto & layer : map_.getLayers()) {
      map_[layer].setConstant(nan);
    }

    for (grid_map::GridMapIterator iterator(map_); !iterator.isPastEnd(); ++iterator) {
      grid_map::Position local;
      map_.getPosition(*iterator, local);
      const double world_x = local.x() + origin_world_x_;
      const double world_y = local.y() + origin_world_y_;

      const bool low = world_x >= course_min_world_x_ &&
        world_x <= ramp_start_world_x_ && std::abs(world_y - pipe_center_y_) <= 0.10;
      const bool ramp = world_x > ramp_start_world_x_ &&
        world_x < ramp_end_world_x_ && std::abs(world_y - pipe_center_y_) <= 0.10;
      const bool high_straight = world_x >= ramp_end_world_x_ && world_x <= 4.40 &&
        std::abs(world_y - pipe_center_y_) <= 0.13;
      const bool turn = world_x >= 4.25 && world_x <= 4.61 &&
        world_y >= -0.40 && world_y <= 1.20;
      if (!(low || ramp || high_straight || turn)) {
        continue;
      }

      double elevation = 0.0;
      double slope = 0.0;
      double traversability = 1.0;
      double source = 1.0;  // modelled flat surface
      double ramp_id = 0.0;
      double variance = 1.0e-4;
      if (ramp) {
        const double t = std::clamp(
          (world_x - ramp_start_world_x_) / ramp_horizontal_length_, 0.0, 1.0);
        elevation = t * ramp_height_;
        slope = ramp_pitch_;
        traversability = 0.70;
        source = 2.0;  // modelled ramp surface
        ramp_id = 1.0;
        variance = 4.0e-4;
      } else if (high_straight || turn) {
        elevation = ramp_height_;
      }

      map_.at("elevation", *iterator) = static_cast<float>(elevation);
      map_.at("elevation_variance", *iterator) = static_cast<float>(variance);
      map_.at("slope", *iterator) = static_cast<float>(slope);
      map_.at("occupancy", *iterator) = 0.0F;
      map_.at("traversability", *iterator) = static_cast<float>(traversability);
      map_.at("map_source", *iterator) = static_cast<float>(source);
      map_.at("ramp_id", *iterator) = static_cast<float>(ramp_id);
    }
  }

  void publishMap()
  {
    map_.setTimestamp(now().nanoseconds());
    auto message = grid_map::GridMapRosConverter::toMessage(map_);
    map_pub_->publish(std::move(message));
  }

  void onImu(const sensor_msgs::msg::Imu::SharedPtr message)
  {
    measured_pitch_ = pitchFromQuaternion(message->orientation);
    have_imu_ = true;
  }

  void onOdom(const nav_msgs::msg::Odometry::SharedPtr message)
  {
    const rclcpp::Time stamp(message->header.stamp);
    if (last_odom_stamp_.nanoseconds() > 0) {
      const double dt = (stamp - last_odom_stamp_).seconds();
      if (dt > 0.0 && dt < 0.5 &&
        state_ >= kEnteringRamp && state_ <= kLeavingRamp)
      {
        surface_distance_ += message->twist.twist.linear.x * dt;
        surface_distance_ = std::clamp(surface_distance_, 0.0, ramp_surface_length_);
      }
    }
    last_odom_stamp_ = stamp;
    have_odom_ = true;
  }

  void onState(const std_msgs::msg::UInt8::SharedPtr message)
  {
    const uint8_t next = message->data;
    if (next == kEnteringRamp && state_ == kLevelBefore) {
      surface_distance_ = 0.0;
    } else if (next == kLevelAfter) {
      surface_distance_ = ramp_surface_length_;
    }
    state_ = next;
    have_state_ = true;
  }

  void publishDiagnostics()
  {
    const double raw_encoder_progress = std::clamp(
      surface_distance_ / ramp_surface_length_, 0.0, 1.0);
    const double encoder_progress = std::clamp(
      ramp_encoder_scale_ * raw_encoder_progress, 0.0, 1.0);
    double progress = encoder_progress;
    if (state_ == kEnteringRamp || state_ == kOnRamp) {
      // Wheel slip can report 100% before the chassis reaches the crest.
      progress = std::min(progress, 0.95);
    } else if (state_ == kLeavingRamp) {
      progress = std::clamp(progress, 0.95, 0.995);
    } else if (state_ == kLevelAfter) {
      progress = 1.0;
    }
    const double local_x = ramp_start_world_x_ - origin_world_x_ +
      progress * ramp_horizontal_length_;
    const double local_y = pipe_center_y_ - origin_world_y_;
    const double height = progress * ramp_height_;
    const bool on_or_after_ramp = state_ >= kEnteringRamp && state_ <= kLevelAfter;
    const double absolute_pitch = std::abs(measured_pitch_);
    const bool pitch_consistent =
      (state_ == kLevelAfter) ? absolute_pitch <= 0.12 :
      (state_ == kOnRamp) ? std::abs(absolute_pitch - ramp_pitch_) <= 0.20 : true;
    const bool valid = have_imu_ && have_odom_ && have_state_ &&
      on_or_after_ramp && pitch_consistent;
    const double expected_pitch =
      (state_ >= kEnteringRamp && state_ <= kLeavingRamp) ? ramp_pitch_ : 0.0;
    const double residual = std::abs(measured_pitch_) - expected_pitch;

    std_msgs::msg::Float32 scalar;
    scalar.data = static_cast<float>(progress);
    progress_pub_->publish(scalar);
    scalar.data = static_cast<float>(height);
    height_pub_->publish(scalar);
    scalar.data = static_cast<float>(residual);
    residual_pub_->publish(scalar);

    std_msgs::msg::Bool valid_message;
    valid_message.data = valid;
    valid_pub_->publish(valid_message);

    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = now();
    pose.header.frame_id = map_frame_;
    pose.pose.position.x = local_x;
    pose.pose.position.y = local_y;
    pose.pose.position.z = height;
    pose.pose.orientation.y = std::sin(0.5 * expected_pitch);
    pose.pose.orientation.w = std::cos(0.5 * expected_pitch);
    pose_pub_->publish(pose);

    std_msgs::msg::Float32MultiArray diagnostics;
    diagnostics.data = {
      static_cast<float>(state_), static_cast<float>(progress),
      static_cast<float>(surface_distance_), static_cast<float>(local_x),
      static_cast<float>(height), static_cast<float>(measured_pitch_),
      static_cast<float>(expected_pitch), static_cast<float>(residual),
      static_cast<float>(encoder_progress), pitch_consistent ? 1.0F : 0.0F,
      static_cast<float>(raw_encoder_progress)};
    diagnostic_pub_->publish(diagnostics);
  }

  static constexpr double course_min_world_x_ = -15.0;
  static constexpr double course_max_world_x_ = 4.61;
  static constexpr double course_min_world_y_ = -0.40;
  static constexpr double course_max_world_y_ = 1.20;
  static constexpr double margin_ = 0.10;
  static constexpr double pipe_center_y_ = 0.10;
  static constexpr double ramp_start_world_x_ = 1.600;
  static constexpr double ramp_end_world_x_ = 2.730;
  static constexpr double ramp_low_z_ = 0.005;
  static constexpr double ramp_high_z_ = 1.134906;
  static constexpr double ramp_horizontal_length_ = ramp_end_world_x_ - ramp_start_world_x_;
  static constexpr double ramp_height_ = ramp_high_z_ - ramp_low_z_;
  static constexpr double ramp_surface_length_ = 1.598061;
  inline static const double ramp_pitch_ = std::atan2(ramp_height_, ramp_horizontal_length_);

  std::string map_frame_;
  std::string odom_topic_;
  std::string imu_topic_;
  std::string state_topic_;
  double origin_world_x_;
  double origin_world_y_;
  double resolution_;
  double map_publish_period_;
  double ramp_encoder_scale_;
  grid_map::GridMap map_;

  uint8_t state_{kLevelBefore};
  double surface_distance_{0.0};
  double measured_pitch_{0.0};
  bool have_imu_{false};
  bool have_odom_{false};
  bool have_state_{false};
  rclcpp::Time last_odom_stamp_{0, 0, RCL_ROS_TIME};

  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr map_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr progress_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr height_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr residual_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr valid_pub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr diagnostic_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr state_sub_;
  rclcpp::TimerBase::SharedPtr map_timer_;
  rclcpp::TimerBase::SharedPtr diagnostic_timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TerrainElevationMap>());
  rclcpp::shutdown();
  return 0;
}
