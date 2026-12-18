#include "finenav_simulator/sim_publishers_node.hpp"

namespace finenav::simulator
{

SimPublishers::SimPublishers(std::shared_ptr<rclcpp::Node> node)
: node_(node),
  tf_broadcaster_(std::make_shared<tf2_ros::TransformBroadcaster>(*node_)),
  static_tf_broadcaster_(std::make_shared<tf2_ros::StaticTransformBroadcaster>(*node_))
{
  trajectory_publisher_ =
    std::make_unique<SimTrajectoryPublisher>(node_.get(), tf_broadcaster_);
  map_to_odom_publisher_ =
    std::make_unique<SimMapToOdomPublisher>(node_.get(), static_tf_broadcaster_);
  gazebo_sensor_tf_publisher_ =
    std::make_unique<SimGazeboSensorTfPublisher>(node_.get(), static_tf_broadcaster_);
}

}  // namespace finenav::simulator

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  
  auto node = std::make_shared<rclcpp::Node>("sim_publishers_node");
  auto sim_publishers = std::make_unique<finenav::simulator::SimPublishers>(node);
  
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
