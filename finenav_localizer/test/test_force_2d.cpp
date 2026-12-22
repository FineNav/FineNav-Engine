// Copyright (c) 2026.
// IWIN-FINS Lab, Shanghai Jiao Tong University, Shanghai, China.
// All rights reserved.

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <unistd.h>

#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>

#include "finenav_core/robot_state/eigen_conversions.hpp"
#include "finenav_localizer/finenav_localizer.hpp"

namespace finenav::localizer {
namespace {

constexpr double kTol = 1e-6;

double extractYaw(const Eigen::Quaterniond& q) {
    const Eigen::Vector3d x_axis = q.matrix().col(0);
    return std::atan2(x_axis.y(), x_axis.x());
}

template <typename PublishFn, typename Pred>
bool spinUntilReceived(PublishFn&& publish, Pred&& done, int max_iterations = 200) {
    for (int i = 0; i < max_iterations; ++i) {
        publish();
        if (done()) {
            return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    return done();
}

rclcpp::NodeOptions makeLocalizerOptions(bool force_2d,
                                         const std::string& pose_topic,
                                         const std::string& twist_topic) {
    rclcpp::NodeOptions opts;
    opts.append_parameter_override("use_sim_time", false);
    opts.append_parameter_override("force_2d_mode", force_2d);
    opts.append_parameter_override("pose_topic", rclcpp::ParameterValue(pose_topic));
    opts.append_parameter_override("pose_smoothing_time", 0.0);
    opts.append_parameter_override("initial_pose_topic", rclcpp::ParameterValue(""));
    opts.append_parameter_override("twist_topic", rclcpp::ParameterValue(twist_topic));
    opts.append_parameter_override("odom_topic", rclcpp::ParameterValue(""));
    opts.append_parameter_override("publish_tf", false);
    opts.append_parameter_override("publish_odom", false);
    return opts;
}

TEST(Force2D, FlattensAbsolutePoseChannel) {
    const std::string pose_topic = "/test_force_2d_pose_" + std::to_string(getpid());
    auto parent = rclcpp::Node::make_shared("force_2d_pose_parent");
    FineNavLocalizer localizer(parent, makeLocalizerOptions(true, pose_topic, ""));

    auto pub_node = rclcpp::Node::make_shared("force_2d_pose_publisher");
    auto pub = pub_node->create_publisher<geometry_msgs::msg::PoseWithCovarianceStamped>(
        pose_topic, rclcpp::SystemDefaultsQoS());
    auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor->add_node(pub_node);

    const double yaw   = 0.9;
    const double pitch = 0.25;
    const double roll  = 0.15;
    const Eigen::Quaterniond q_3d =
        Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());

    geometry_msgs::msg::PoseWithCovarianceStamped msg;
    msg.header.stamp         = pub_node->now();
    msg.pose.pose.position.x = 1.5;
    msg.pose.pose.position.y = -2.5;
    msg.pose.pose.position.z = 3.0;
    msg.pose.pose.orientation.w = q_3d.w();
    msg.pose.pose.orientation.x = q_3d.x();
    msg.pose.pose.orientation.y = q_3d.y();
    msg.pose.pose.orientation.z = q_3d.z();

    std::optional<core::RobotState> state;
    const bool received = spinUntilReceived(
        [&]() {
            pub->publish(msg);
            executor->spin_some();
        },
        [&]() {
            state = localizer.getRobotState();
            return state.has_value();
        });
    ASSERT_TRUE(received);

    EXPECT_NEAR(state->pose.position.x, 1.5, kTol);
    EXPECT_NEAR(state->pose.position.y, -2.5, kTol);
    EXPECT_NEAR(state->pose.position.z, 0.0, kTol);

    Eigen::Quaterniond ori;
    core::fromMsg(*state, ori);
    EXPECT_NEAR(ori.x(), 0.0, kTol);
    EXPECT_NEAR(ori.y(), 0.0, kTol);
    EXPECT_NEAR(extractYaw(ori), yaw, kTol);

    EXPECT_NEAR(state->twist.linear.z, 0.0, kTol);
    EXPECT_NEAR(state->twist.angular.x, 0.0, kTol);
    EXPECT_NEAR(state->twist.angular.y, 0.0, kTol);
}

TEST(Force2D, FlattensTwistChannel) {
    const std::string twist_topic = "/test_force_2d_twist_" + std::to_string(getpid());
    auto parent = rclcpp::Node::make_shared("force_2d_twist_parent");
    FineNavLocalizer localizer(parent, makeLocalizerOptions(true, "", twist_topic));

    auto pub_node = rclcpp::Node::make_shared("force_2d_twist_publisher");
    auto pub = pub_node->create_publisher<geometry_msgs::msg::TwistWithCovarianceStamped>(
        twist_topic, rclcpp::SystemDefaultsQoS());
    auto executor = std::make_shared<rclcpp::executors::SingleThreadedExecutor>();
    executor->add_node(pub_node);

    geometry_msgs::msg::TwistWithCovarianceStamped msg;
    msg.header.stamp         = pub_node->now();
    msg.twist.twist.linear.x  = 0.5;
    msg.twist.twist.linear.y  = -0.3;
    msg.twist.twist.linear.z  = 0.7;
    msg.twist.twist.angular.x = 0.1;
    msg.twist.twist.angular.y = 0.2;
    msg.twist.twist.angular.z = 0.4;

    std::optional<core::RobotState> state;
    const bool received = spinUntilReceived(
        [&]() {
            pub->publish(msg);
            executor->spin_some();
        },
        [&]() {
            state = localizer.getRobotState();
            return state.has_value();
        });
    ASSERT_TRUE(received);

    EXPECT_NEAR(state->twist.linear.x, 0.5, kTol);
    EXPECT_NEAR(state->twist.linear.y, -0.3, kTol);
    EXPECT_NEAR(state->twist.linear.z, 0.0, kTol);
    EXPECT_NEAR(state->twist.angular.x, 0.0, kTol);
    EXPECT_NEAR(state->twist.angular.y, 0.0, kTol);
    EXPECT_NEAR(state->twist.angular.z, 0.4, kTol);
}

}  // namespace
}  // namespace finenav::localizer

int main(int argc, char** argv) {
    testing::InitGoogleTest(&argc, argv);
    rclcpp::init(argc, argv);
    const int result = RUN_ALL_TESTS();
    rclcpp::shutdown();
    return result;
}
