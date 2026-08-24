include "map_builder.lua"
include "trajectory_builder.lua"

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,
  map_frame = "map",
  -- Gazebo's IMU message is expressed directly in base_footprint, satisfying
  -- Cartographer's requirement that IMU and tracking frames are colocated.
  tracking_frame = "base_footprint",
  -- EKF owns odom->base_footprint; Cartographer publishes map->odom.
  published_frame = "odom",
  odom_frame = "odom",
  provide_odom_frame = false,
  publish_frame_projected_to_2d = true,
  use_pose_extrapolator = true,
  use_odometry = true,
  use_nav_sat = false,
  use_landmarks = false,
  num_laser_scans = 1,
  num_multi_echo_laser_scans = 0,
  num_subdivisions_per_laser_scan = 1,
  num_point_clouds = 0,
  lookup_transform_timeout_sec = 0.25,
  submap_publish_period_sec = 0.3,
  pose_publish_period_sec = 0.02,
  trajectory_publish_period_sec = 0.03,
  rangefinder_sampling_ratio = 1.0,
  odometry_sampling_ratio = 1.0,
  fixed_frame_pose_sampling_ratio = 1.0,
  imu_sampling_ratio = 1.0,
  landmarks_sampling_ratio = 1.0,
}

MAP_BUILDER.use_trajectory_builder_2d = true
MAP_BUILDER.num_background_threads = 4

TRAJECTORY_BUILDER_2D.use_imu_data = true
TRAJECTORY_BUILDER_2D.min_range = 0.05
TRAJECTORY_BUILDER_2D.max_range = 12.0
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 12.0
TRAJECTORY_BUILDER_2D.num_accumulated_range_data = 1
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 45
TRAJECTORY_BUILDER_2D.submaps.grid_options_2d.resolution = 0.02
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true

-- The robot moves slowly through a long straight pipe.  Cartographer's
-- defaults (5 s / 0.20 m) discard almost all straight-line insertions, so
-- parallel wall hits never accumulate above the occupied threshold while
-- the frequently turning T junction does.  Insert scans densely enough to
-- give the straight walls repeated observations.
TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds = 0.5
TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.03
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(0.5)

-- A strong hit makes the observed wall unambiguous.  Keep misses weak so
-- small pose changes do not erase a wall that was inserted moments earlier.
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.probability_grid_range_data_inserter.hit_probability = 0.70
TRAJECTORY_BUILDER_2D.submaps.range_data_inserter.probability_grid_range_data_inserter.miss_probability = 0.49

-- In a repetitive straight pipe, trust EKF odometry as the longitudinal
-- prediction and use the laser primarily for lateral/yaw refinement.
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.translation_weight = 40.0
TRAJECTORY_BUILDER_2D.ceres_scan_matcher.rotation_weight = 60.0
POSE_GRAPH.optimization_problem.odometry_translation_weight = 1.0e4
POSE_GRAPH.optimization_problem.odometry_rotation_weight = 1.0e4
POSE_GRAPH.optimize_every_n_nodes = 45

-- The course is topologically open and its long pipe sections are highly
-- repetitive.  Loop-closure candidates at the T junction can therefore
-- score highly against the start of the pipe and pull the map back to the
-- origin.  Keep local SLAM, EKF odometry and the explicit ramp anchor, but
-- effectively disable automatic intra/inter-trajectory loop closure.  A
-- literal zero makes FixedRatioSampler emit a warning for every candidate;
-- the tiny ratios below avoid that warning.  The strict score and 0.5 m
-- search radius remain the hard safeguards against a T-to-origin match.
POSE_GRAPH.constraint_builder.sampling_ratio = 1.0e-6
POSE_GRAPH.global_sampling_ratio = 1.0e-6
POSE_GRAPH.constraint_builder.max_constraint_distance = 0.5
POSE_GRAPH.constraint_builder.min_score = 0.95
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.99

return options
