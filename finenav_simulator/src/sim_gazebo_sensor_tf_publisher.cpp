#include "finenav_simulator/sim_gazebo_sensor_tf_publisher.hpp"

#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"

namespace finenav::simulator
{

SimGazeboSensorTfPublisher::SimGazeboSensorTfPublisher(
  rclcpp::Node * node, std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster)
: node_(node), static_tf_broadcaster_(static_tf_broadcaster)
{
  PublishStaticTransform("imu", "fine_robot/imu/imu_sensor");
  PublishStaticTransform("lidar_frame", "fine_robot/base_lidar/gpu_lidar"); // TODO: xxx, xx_frame 命名统一
}

void SimGazeboSensorTfPublisher::PublishStaticTransform(
  const std::string & parent_frame, const std::string & child_frame)
{
  geometry_msgs::msg::TransformStamped transform;
  transform.header.stamp = node_->get_clock()->now();
  transform.header.frame_id = parent_frame;
  transform.child_frame_id = child_frame;
  transform.transform.rotation.w = 1.0;
  static_tf_broadcaster_->sendTransform(transform);
}

}  // namespace finenav::simulator
