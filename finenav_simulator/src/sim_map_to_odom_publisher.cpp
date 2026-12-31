#include "finenav_simulator/sim_map_to_odom_publisher.hpp"

#include <string>

namespace finenav::simulator
{

SimMapToOdomPublisher::SimMapToOdomPublisher(
  rclcpp::Node * node, std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster)
: node_(node),
  static_tf_broadcaster_(static_tf_broadcaster)
{
  enable_identity_map_to_odom_ =
    node_->declare_parameter("enable_identity_map_to_odom", false);
  map_frame_ = node_->declare_parameter("map_frame", "map");
  odom_frame_ = node_->declare_parameter("odom_frame", "odom");

  if (enable_identity_map_to_odom_) {
    PublishIdentityMapToOdom();
  }
}

void SimMapToOdomPublisher::PublishIdentityMapToOdom() const
{
  geometry_msgs::msg::TransformStamped transform;
  transform.header.stamp = node_->get_clock()->now();
  transform.header.frame_id = map_frame_;
  transform.child_frame_id = odom_frame_;
  transform.transform.rotation.w = 1.0;
  static_tf_broadcaster_->sendTransform(transform);
}

}  // namespace finenav::simulator
