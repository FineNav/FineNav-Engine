#include "finenav_simulator/sim_gazebo_sensor_tf_publisher.hpp"

#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"

namespace finenav::simulator
{

SimGazeboSensorTfPublisher::SimGazeboSensorTfPublisher(
  rclcpp::Node * node, std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster)
: node_(node), static_tf_broadcaster_(static_tf_broadcaster)
{
  PublishStaticTransform("imu_frame", "fine_robot/imu_frame/imu_sensor");
  PublishStaticTransform("lidar_frame", "fine_robot/lidar_frame/gpu_lidar");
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
