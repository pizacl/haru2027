#pragma once

#include <haru27_navigation/odometry.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <cmath>

namespace haru27_hardware {

// The red start pose registers both estimators with the field.
template <typename Estimate>
inline nav_msgs::msg::Odometry odometry_message(
    const Estimate& odometry,
    const builtin_interfaces::msg::Time& stamp) {
  nav_msgs::msg::Odometry message;
  message.header.stamp = stamp;
  message.header.frame_id = "map";
  message.child_frame_id = "base_link";
  const auto p = odometry.pose();
  const auto v = odometry.body_velocity();
  message.pose.pose.position.x = p.x;
  message.pose.pose.position.y = p.y;
  message.pose.pose.position.z = 0.16;  // fixed chassis datum above the floor
  message.pose.pose.orientation.w = std::cos(0.5*p.yaw);
  message.pose.pose.orientation.z = std::sin(0.5*p.yaw);
  message.twist.twist.linear.x = v.vx;
  message.twist.twist.linear.y = v.vy;
  message.twist.twist.angular.z = v.w;
  return message;
}

}  // namespace haru27_hardware
