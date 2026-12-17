#include <haru27_hardware/odometry_message.hpp>
#include <haru27_navigation/deskew.hpp>
#include <haru27_navigation/planar_iekf.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <deque>
#include <fstream>
#include <iterator>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace {

using Imu = sensor_msgs::msg::Imu;
using Joints = sensor_msgs::msg::JointState;
using Odom = nav_msgs::msg::Odometry;
using Scan = sensor_msgs::msg::LaserScan;
using Stamp = builtin_interfaces::msg::Time;
using haru27_navigation::Pose;
using haru27_navigation::Segment2;
using haru27_navigation::SwerveOdometry;
using haru27_navigation::Velocity;

constexpr std::int64_t kHistoryNs = 500'000'000;

std::int64_t timestamp(const Stamp& stamp) {
  if (stamp.sec < 0 || stamp.nanosec >= 1'000'000'000u) return -1;
  return rclcpp::Time(stamp).nanoseconds();
}

std::vector<Segment2> load_map(const std::string& path) {
  std::ifstream input(path);
  if (!input) throw std::invalid_argument("Cannot open field_map: " + path);
  std::vector<Segment2> walls;
  std::string line;
  while (std::getline(input, line)) {
    std::istringstream row(line);
    if ((row >> std::ws).eof()) continue;
    Segment2 s{};
    char a, b, c;
    if (!(row >> s.x1 >> a >> s.y1 >> b >> s.x2 >> c >> s.y2) ||
        a != ',' || b != ',' || c != ',' || !(row >> std::ws).eof() ||
        !std::isfinite(s.x1 + s.x2 + s.y1 + s.y2) ||
        std::hypot(s.x2 - s.x1, s.y2 - s.y1) <= 1e-9)
      throw std::invalid_argument("Expected x1,y1,x2,y2 in field_map: " + line);
    walls.push_back(s);
  }
  if (walls.empty() || input.bad()) throw std::invalid_argument("Invalid field_map: " + path);
  return walls;
}

// Hardware-side input boundary. A driver supplies all eight synchronous
// encoder positions in a single stamped JointState, with drive angles unwrapped.
class HardwareNode final : public rclcpp::Node {
 public:
  HardwareNode() : Node("haru27_hardware") {
    start_ = {declare_parameter("start_x", -3.112), declare_parameter("start_y", 0.0),
              declare_parameter("start_yaw", 0.0)};
    reduction_ = declare_parameter("drive_reduction", 1.0);
    if (!std::isfinite(start_.x) || !std::isfinite(start_.y) || !std::isfinite(start_.yaw) ||
        !std::isfinite(reduction_) || reduction_ <= 0)
      throw std::invalid_argument("Invalid start pose or drive_reduction");
    const auto source = declare_parameter<std::string>("odometry_source", "swerve");
    if (source == "iekf") {
      filter_.emplace(load_map(declare_parameter<std::string>("field_map", "")));
      lidar_ = {declare_parameter("lidar_x", -0.320), declare_parameter("lidar_y", 0.0),
                declare_parameter("lidar_yaw", 3.14159265358979323846)};
      if (!std::isfinite(lidar_.x + lidar_.y + lidar_.yaw))
        throw std::invalid_argument("Invalid LiDAR mounting pose");
      imu_ = create_subscription<Imu>("red/imu", rclcpp::SensorDataQoS().keep_last(64),
          [this](const Imu& msg) { receive_imu(msg); });
      scan_ = create_subscription<Scan>("red/scan", rclcpp::SensorDataQoS(),
          [this](Scan::ConstSharedPtr msg) { receive_scan(std::move(msg)); });
    } else if (source != "swerve") {
      throw std::invalid_argument("odometry_source must be swerve or iekf");
    }
    odom_ = create_publisher<Odom>("red/odom", 1);
    joints_ = create_subscription<Joints>("red/joint_states", rclcpp::SensorDataQoS(),
        [this](const Joints& msg) { receive(msg); });
  }

 private:
  void receive(const Joints& msg) {
    static constexpr std::array<const char*, 8> names{
        "fl_steer", "fl_drive", "fr_steer", "fr_drive",
        "rl_steer", "rl_drive", "rr_steer", "rr_drive"};
    if (msg.position.size() != msg.name.size()) return;
    SwerveOdometry::Angles steering{}, drive{};
    unsigned mask = 0;
    for (std::size_t i = 0; i < msg.name.size(); ++i) {
      const auto it = std::find(names.begin(), names.end(), msg.name[i]);
      if (it == names.end()) continue;
      const auto k = it - names.begin();
      if ((mask & (1u << k)) || !std::isfinite(msg.position[i])) return;
      mask |= 1u << k;
      if (k % 2) drive[k / 2] = msg.position[i] / reduction_;
      else steering[k / 2] = msg.position[i];
    }
    if (mask != 0xff) return;
    const auto ns = timestamp(msg.header.stamp);
    if (ns <= last_ns_) return;
    if (last_ns_ < 0) {
      estimate_.reset(start_, steering, drive);
    } else {
      estimate_.update((ns - last_ns_) * 1e-9, steering, drive);
    }
    last_ns_ = ns;
    if (!filter_) {
      publish(ns, estimate_);
      return;
    }
    wheels_.push_back({ns, estimate_.body_velocity(), estimate_.residual_mps()});
    synchronize();
  }

  template <typename Estimate>
  void publish(std::int64_t ns, const Estimate& estimate) {
    if (publish_ns_ >= 0 && ns - publish_ns_ < 10'000'000) return;
    const Stamp stamp = rclcpp::Time(ns, RCL_ROS_TIME);
    odom_->publish(haru27_hardware::odometry_message(estimate, stamp));
    publish_ns_ = ns;
  }

  struct Inertial { std::int64_t ns; double ax, ay, wz; };
  struct Wheel { std::int64_t ns; Velocity velocity; double residual; };
  struct State { std::int64_t ns; Pose pose; };

  void receive_imu(const Imu& msg) {
    const auto ns = timestamp(msg.header.stamp);
    const auto& a = msg.linear_acceleration;
    const double wz = msg.angular_velocity.z;
    if (ns < 0 || (!inertial_.empty() && ns <= inertial_.back().ns) ||
        msg.angular_velocity_covariance[0] < 0 || msg.linear_acceleration_covariance[0] < 0 ||
        !std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(wz)) return;
    inertial_.push_back({ns, a.x, a.y, wz});
    synchronize();
  }

  template <typename T>
  static void trim(std::deque<T>& queue) {
    while (!queue.empty() && queue.back().ns - queue.front().ns > kHistoryNs)
      queue.pop_front();
  }

  // Fuse at encoder timestamps. IMU samples are interval means stamped at
  // the end; split an interval when a wheel sample falls inside it.
  void synchronize() {
    trim(inertial_);
    trim(wheels_);
    while (!wheels_.empty() && !inertial_.empty() && wheels_.front().ns <= inertial_.back().ns) {
      const auto wheel = wheels_.front();
      wheels_.pop_front();
      if (wheel.ns < inertial_.front().ns) continue;
      const bool restart = history_.empty() || history_.back().ns < inertial_.front().ns ||
                           wheel.ns - history_.back().ns > kHistoryNs;
      if (restart) {
        // Never integrate a single reading across an uncovered time gap.
        epoch_ = wheel.ns;
        filter_->reset(history_.empty() ? start_ : filter_->pose());
        history_.clear();
      }
      while (inertial_.size() > 1 && inertial_[1].ns <= wheel.ns) {
        inertial_.pop_front();
        const auto& sample = inertial_.front();
        if (!restart && sample.ns < wheel.ns) {
          predict(sample.ns, sample);
          history_.push_back({sample.ns, filter_->pose()});
        }
      }
      if (!restart) {
        predict(wheel.ns, inertial_[inertial_.front().ns == wheel.ns ? 0 : 1]);
        filter_->wheels(wheel.velocity, wheel.residual);
      }
      history_.push_back({wheel.ns, filter_->pose()});
      trim(history_);
      correct_scan();
      publish(wheel.ns, *filter_);
    }
  }

  void predict(std::int64_t ns, const Inertial& sample) {
    filter_->predict((ns - epoch_) * 1e-9, sample.ax, sample.ay, sample.wz);
  }

  void receive_scan(Scan::ConstSharedPtr msg) {
    const auto ns = timestamp(msg->header.stamp);
    if (history_.empty() || ns < history_.front().ns || ns <= last_scan_ns_ ||
        ns > history_.back().ns + kHistoryNs || msg->ranges.empty() ||
        !std::isfinite(msg->angle_min) || !std::isfinite(msg->angle_increment) ||
        msg->angle_increment == 0 || !(msg->range_min >= 0 && msg->range_max > msg->range_min) ||
        !std::isfinite(msg->time_increment) || msg->time_increment < 0) return;
    const double duration = (msg->ranges.size() - 1) * (1e9 * msg->time_increment);
    if (duration > kHistoryNs) return;
    last_scan_ns_ = ns;
    scan_end_ns_ = ns + std::llround(duration);
    pending_ = std::move(msg);
    correct_scan();
  }

  void correct_scan() {
    if (!pending_ || scan_end_ns_ > history_.back().ns) return;
    auto msg = std::move(pending_);
    if (last_scan_ns_ < history_.front().ns) return;
    sweep_.clear();
    auto it = history_.begin();
    for (std::size_t i = 0; i < msg->ranges.size(); ++i) {
      const double range = msg->ranges[i];
      if (!std::isfinite(range) || range < msg->range_min || range > msg->range_max) continue;
      const auto ns = last_scan_ns_ + std::llround(i * (1e9 * msg->time_increment));
      while (std::next(it) != history_.end() && std::next(it)->ns <= ns) ++it;
      auto p = it->pose;
      if (it->ns < ns) {
        const auto& next = *std::next(it);
        const double f = static_cast<double>(ns - it->ns) / (next.ns - it->ns);
        p.x += f * (next.pose.x - p.x);
        p.y += f * (next.pose.y - p.y);
        p.yaw += f * (next.pose.yaw - p.yaw);
      }
      sweep_.add(p, lidar_.x, lidar_.y, lidar_.yaw + msg->angle_min + i * msg->angle_increment, range);
    }
    const auto before = filter_->pose();
    if (!filter_->correct(sweep_.finish(before)).accepted) return;
    // Keep the history in the same map frame after a delayed correction.
    const auto after = filter_->pose();
    const double yaw = after.yaw - before.yaw, c = std::cos(yaw), s = std::sin(yaw);
    for (auto& state : history_) {
      const double x = state.pose.x - before.x, y = state.pose.y - before.y;
      state.pose = {after.x + c * x - s * y, after.y + s * x + c * y, state.pose.yaw + yaw};
    }
  }

  SwerveOdometry estimate_;
  std::optional<haru27_navigation::PlanarIekf> filter_;
  haru27_navigation::Sweep sweep_;
  std::deque<Inertial> inertial_;
  std::deque<Wheel> wheels_;
  std::deque<State> history_;
  Scan::ConstSharedPtr pending_;
  Pose start_{}, lidar_{};
  double reduction_{};
  std::int64_t last_ns_{-1}, publish_ns_{-1};
  std::int64_t epoch_{}, last_scan_ns_{-1}, scan_end_ns_{};
  rclcpp::Publisher<Odom>::SharedPtr odom_;
  rclcpp::Subscription<Joints>::SharedPtr joints_;
  rclcpp::Subscription<Imu>::SharedPtr imu_;
  rclcpp::Subscription<Scan>::SharedPtr scan_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<HardwareNode>());
  } catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("haru27_hardware"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
