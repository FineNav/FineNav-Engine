#pragma once

#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/static_transform_broadcaster.h"
#include "tf2_ros/transform_broadcaster.h"

#include "finenav_simulator/sim_map_to_odom_publisher.hpp"
#include "finenav_simulator/sim_trajectory_publisher.hpp"
#include "finenav_simulator/sim_gazebo_sensor_tf_publisher.hpp"

namespace finenav::simulator
{

class SimPublishers
{
public:
  explicit SimPublishers(std::shared_ptr<rclcpp::Node> node);

private:
  std::shared_ptr<rclcpp::Node> node_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;
  std::unique_ptr<SimTrajectoryPublisher> trajectory_publisher_;
  std::unique_ptr<SimMapToOdomPublisher> map_to_odom_publisher_;
  std::unique_ptr<SimGazeboSensorTfPublisher> gazebo_sensor_tf_publisher_;
};

}  // namespace finenav::simulator
