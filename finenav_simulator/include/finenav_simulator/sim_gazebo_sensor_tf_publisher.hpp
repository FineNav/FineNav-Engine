#pragma once

#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/static_transform_broadcaster.h"

namespace finenav::simulator
{
class SimGazeboSensorTfPublisher // TODO： 不合ROS TF标准，只有唯一 /imu /lidar frame_id
{
public:
  SimGazeboSensorTfPublisher(
    rclcpp::Node * node, std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster);

private:
  void PublishStaticTransform(
    const std::string & parent_frame, const std::string & child_frame);

  rclcpp::Node * node_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;
};

}  // namespace finenav::simulator
