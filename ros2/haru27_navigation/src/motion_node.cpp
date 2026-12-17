#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <haru27_navigation/motion.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>

#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

namespace {

using Goal = geometry_msgs::msg::PoseStamped;
using Odom = nav_msgs::msg::Odometry;
using Path = nav_msgs::msg::Path;
using Twist = geometry_msgs::msg::Twist;
using haru27_navigation::Motion;
using haru27_navigation::Pose;

std::optional<Pose> planar_pose(const geometry_msgs::msg::Pose& msg) {
  const auto& q = msg.orientation;
  const double n = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  if (!std::isfinite(msg.position.x) || !std::isfinite(msg.position.y) ||
      !std::isfinite(n) || n < 1e-12) {
    return std::nullopt;
  }
  return Pose{msg.position.x, msg.position.y,
              std::atan2(2.0 * (q.w * q.z + q.x * q.y), n - 2.0 * (q.y * q.y + q.z * q.z))};
}

class MotionNode final : public rclcpp::Node {
 public:
  MotionNode() : Node("haru27_motion") {
    vmax_ = declare_parameter("vmax", 3.0);
    amax_ = declare_parameter("amax", 3.0);
    if (!(vmax_ > 0 && amax_ > 0) || !std::isfinite(vmax_) || !std::isfinite(amax_)) {
      throw std::invalid_argument("vmax and amax must be finite and positive");
    }
    commands_ = create_publisher<Twist>("red/cmd_vel", 1);
    goals_ = create_subscription<Goal>("red/goal_pose", 1, [this](const Goal& msg) {
      auto pose = planar_pose(msg.pose);
      if (msg.header.frame_id != "map" || !pose) {
        RCLCPP_WARN(get_logger(), "Ignoring invalid goal. Expected a finite pose in map.");
        return;
      }
      pending_ = {*pose};
    });
    paths_ = create_subscription<Path>("red/goal_path", 1, [this](const Path& msg) {
      if (msg.header.frame_id != "map" || msg.poses.empty()) {
        RCLCPP_WARN(get_logger(), "Ignoring path. Expected at least one pose in map.");
        return;
      }
      std::vector<Pose> points;
      points.reserve(msg.poses.size());
      for (const auto& point : msg.poses) {
        const auto pose = planar_pose(point.pose);
        const auto& frame = point.header.frame_id;
        if (!pose || (!frame.empty() && frame != "map")) {
          RCLCPP_WARN(get_logger(), "Ignoring path with invalid pose or mismatched frame.");
          return;
        }
        points.push_back(*pose);
      }
      pending_ = std::move(points);
    });
    odom_ = create_subscription<Odom>("red/odom", 1, [this](const Odom& msg) { update(msg); });
  }

 private:
  void update(const Odom& msg) {
    const auto stamp = rclcpp::Time(msg.header.stamp).nanoseconds();
    if (stamp < last_ns_) {
      // Simulation reset cancels the old goal, including one held at rest.
      pending_.clear();
      goal_.reset();
      commands_->publish(Twist{});
      last_ns_ = stamp;
      return;
    }
    if (stamp - last_ns_ < 10'000'000) return;
    last_ns_ = stamp;
    if (!goal_ && pending_.empty()) return;
    const auto pose = planar_pose(msg.pose.pose);
    const auto& twist = msg.twist.twist;
    if (msg.header.frame_id != "map" || msg.child_frame_id != "base_link" || !pose ||
        !std::isfinite(twist.linear.x) || !std::isfinite(twist.linear.y) ||
        !std::isfinite(twist.angular.z)) {
      commands_->publish(Twist{});
      return;
    }
    if (!pending_.empty()) {
      // Plan atomically. Callers must allow clearance for rounded corners.
      // A rejected replacement leaves the current trajectory intact.
      Motion next;
      try {
        next.plan_route(*pose, pending_, vmax_, amax_);
        motion_ = std::move(next);
        goal_ = pending_.back();
        start_ns_ = stamp;
        arrived_ = false;
      } catch (const std::exception& e) {
        RCLCPP_WARN(get_logger(), "Ignoring infeasible route: %s", e.what());
      }
      pending_.clear();
      if (!goal_) {
        commands_->publish(Twist{});
        return;
      }
    }

    const double elapsed = (stamp - start_ns_) * 1e-9;
    if (!arrived_ && elapsed >= motion_.duration() &&
        std::hypot(goal_->x - pose->x, goal_->y - pose->y) <= 0.002 &&
        std::abs(std::remainder(goal_->yaw - pose->yaw, 6.283185307179586)) <= 0.003 &&
        std::hypot(twist.linear.x, twist.linear.y) <= 0.010 && std::abs(twist.angular.z) <= 0.015) {
      arrived_ = true;
      RCLCPP_INFO(get_logger(), "Goal reached in %.3f simulation seconds", elapsed);
    }
    Twist command;
    if (!arrived_) {
      const double c = std::cos(pose->yaw), s = std::sin(pose->yaw);
      const auto world = motion_.update(elapsed, *pose,
          {c * twist.linear.x - s * twist.linear.y, s * twist.linear.x + c * twist.linear.y,
           twist.angular.z});
      command.linear.x = c * world.vx + s * world.vy;
      command.linear.y = -s * world.vx + c * world.vy;
      command.angular.z = world.w;
    }
    commands_->publish(command);
  }

  Motion motion_;
  std::optional<Pose> goal_;
  std::vector<Pose> pending_;
  bool arrived_{};
  double vmax_{}, amax_{};
  std::int64_t start_ns_{}, last_ns_{-10'000'000};
  rclcpp::Publisher<Twist>::SharedPtr commands_;
  rclcpp::Subscription<Odom>::SharedPtr odom_;
  rclcpp::Subscription<Goal>::SharedPtr goals_;
  rclcpp::Subscription<Path>::SharedPtr paths_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MotionNode>());
  rclcpp::shutdown();
  return 0;
}
