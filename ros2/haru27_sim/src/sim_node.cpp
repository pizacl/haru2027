#include "mujoco_odometry.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <haru27_hardware/odometry_message.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <haru27_navigation/drive.hpp>
#include <haru27_navigation/swerve.hpp>
#include <mujoco/mujoco.h>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rosgraph_msgs/msg/clock.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

namespace {

using Clock = rosgraph_msgs::msg::Clock;
using Joints = sensor_msgs::msg::JointState;
using Odom = nav_msgs::msg::Odometry;
using SetBool = std_srvs::srv::SetBool;
using Trigger = std_srvs::srv::Trigger;
using Twist = geometry_msgs::msg::Twist;

constexpr double kCommandTimeout = 0.25;  // simulation seconds
constexpr int kPublishEvery = 5;           // 100 Hz at the field's 2 ms step

// MuJoCo assigns different indices to joints, coordinates, velocities and controls.
struct Axis {
  int position;
  int velocity;
  int control;
};

class SimNode final : public rclcpp::Node {
 public:
  SimNode() : Node("haru27_sim") {
    const auto source = declare_parameter<std::string>("odometry_source", "iekf");
    source_ = haru27_sim::pose_source(source);
    supply_.voltage = declare_parameter("battery_voltage", supply_.voltage);
    supply_.current_limit = declare_parameter("drive_current_limit", supply_.current_limit);
    supply_.resistance = declare_parameter("battery_resistance", supply_.resistance);
    supply_.validate();
    const auto path = ament_index_cpp::get_package_share_directory("haru27_sim") +
                      "/models/arena.xml";
    char error[1024] = {};
    model_.reset(mj_loadXML(path.c_str(), nullptr, error, sizeof(error)));
    if (!model_) {
      throw std::runtime_error("Failed to load " + path + ": " + error);
    }
    data_.reset(mj_makeData(model_.get()));
    if (!data_) throw std::runtime_error("mj_makeData failed");
    const auto seed = declare_parameter("sensor_seed", 27);
    if (seed < 0) throw std::invalid_argument("negative sensor_seed");
    encoders_.emplace(*model_, source_, haru27_sim::SensorConfig{
        static_cast<unsigned>(seed), declare_parameter("lidar_mask_deg", 0.),
        declare_parameter("lidar_bias_mm", 0.)});
    const int base = lookup(mjOBJ_JOINT, "base_free");
    base_position_ = model_->jnt_qposadr[base];
    base_velocity_ = model_->jnt_dofadr[base];

    for (const std::string wheel : {"fl", "fr", "rl", "rr"}) {
      for (const auto* suffix : {"_steer", "_drive"}) {
        const auto name = wheel + suffix;
        const int joint = lookup(mjOBJ_JOINT, name);
        axes_[joints_.name.size()] = {model_->jnt_qposadr[joint], model_->jnt_dofadr[joint],
                                      lookup(mjOBJ_ACTUATOR, name + "_cmd")};
        joints_.name.push_back(name);
      }
    }
    joints_.position.resize(axes_.size());
    joints_.velocity.resize(axes_.size());

    clock_pub_ = create_publisher<Clock>("/clock", 10);
    odom_pub_ = create_publisher<Odom>("red/odom", 10);
    if (declare_parameter("publish_ground_truth", false))
      truth_pub_ = create_publisher<Odom>("red/ground_truth", 10);
    joints_pub_ = create_publisher<Joints>("red/joint_states", 10);
    command_sub_ = create_subscription<Twist>(
        "red/cmd_vel", 1, [this](const Twist& msg) {
          if (!std::isfinite(msg.linear.x) || !std::isfinite(msg.linear.y) ||
              !std::isfinite(msg.angular.z)) {
            command_ = Twist{};
            return;
          }
          command_ = msg;
          expires_at_ = data_->time + kCommandTimeout;
        });
    pause_ = create_service<SetBool>(
        "sim/pause", [this](SetBool::Request::SharedPtr req, SetBool::Response::SharedPtr res) {
          paused_ = req->data;
          publish_state();
          res->success = true;
        });
    reset_ = create_service<Trigger>(
        "sim/reset", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
          reset();
          res->success = true;
        });
    step_ = create_service<Trigger>(
        "sim/step", [this](Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
          if (!paused_) {
            res->message = "Pause the simulation before stepping";
            return;
          }
          advance();
          publish_state();
          res->success = true;
        });

    reset();
    // A wall timer keeps reset and resume usable when simulated time is frozen.
    const auto dt = std::chrono::duration<double>(model_->opt.timestep);
    timer_ = create_wall_timer(dt, [this] {
      if (!paused_) {
        advance();
        if (steps_ % kPublishEvery == 0) {
          publish_state();
        }
      }
    });
    RCLCPP_INFO(get_logger(), "MuJoCo %s, %zu actuators, dt %.3f s, odometry %s",
                mj_versionString(), static_cast<std::size_t>(model_->nu),
                model_->opt.timestep, source.c_str());
  }

 private:
  int lookup(mjtObj type, const std::string& name) const {
    const int id = mj_name2id(model_.get(), type, name.c_str());
    if (id < 0) {
      throw std::runtime_error("Missing MJCF object: " + name);
    }
    return id;
  }

  void reset() {
    mj_resetData(model_.get(), data_.get());
    encoders_->reset(*data_);
    command_ = Twist{};
    expires_at_ = 0.0;
    steps_ = 0;
    publish_state();
  }

  void advance() {
    if (data_->time >= expires_at_) {
      command_ = Twist{};
    }
    std::array<double, 4> angles{};
    for (std::size_t i = 0; i < angles.size(); ++i) {
      angles[i] = data_->qpos[axes_[2 * i].position];
    }
    const auto targets = haru27_navigation::swerve(
        command_.linear.x, command_.linear.y, command_.angular.z, angles);
    haru27_navigation::drive::Wheels requested{}, measured{};
    for (std::size_t i = 0; i < targets.size(); ++i) {
      data_->ctrl[axes_[2 * i].control] =
          haru27_navigation::steering_target(targets[i].steering, angles[i]);
      requested[i] = targets[i].speed;
      measured[i] = data_->qvel[axes_[2 * i + 1].velocity];
    }
    const auto drives = haru27_navigation::drive::setpoints(requested, measured, supply_);
    for (std::size_t i = 0; i < targets.size(); ++i) {
      data_->ctrl[axes_[2 * i + 1].control] = drives.velocity[i];
    }
    mj_step(model_.get(), data_.get());
    encoders_->update(*data_);
    ++steps_;
  }

  void publish_state() {
    Clock clock;
    clock.clock = rclcpp::Time(std::llround(data_->time * 1e9), RCL_ROS_TIME);
    clock_pub_->publish(clock);

    if (source_ != haru27_sim::PoseSource::GroundTruth)
      odom_pub_->publish(haru27_hardware::odometry_message(*encoders_, clock.clock));
    if (source_ == haru27_sim::PoseSource::GroundTruth || truth_pub_) {
      const auto truth = ground_truth(clock);
      if (source_ == haru27_sim::PoseSource::GroundTruth) odom_pub_->publish(truth);
      if (truth_pub_) truth_pub_->publish(truth);
    }

    joints_.header.stamp = clock.clock;
    for (std::size_t i = 0; i < axes_.size(); ++i) {
      joints_.position[i] = data_->qpos[axes_[i].position];
      joints_.velocity[i] = data_->qvel[axes_[i].velocity];
    }
    joints_pub_->publish(joints_);
  }

  Odom ground_truth(const Clock& clock) const {
    // Read the post-integration free joint. Its linear velocity is in world
    // coordinates, its angular velocity already in the child frame.
    const auto* q = data_->qpos + base_position_;
    const auto* v = data_->qvel + base_velocity_;
    mjtNum inverse[4], local[3];
    mju_negQuat(inverse, q + 3);
    mju_rotVecQuat(local, v, inverse);

    Odom odom;
    odom.header.stamp = clock.clock;
    odom.header.frame_id = "map";
    odom.child_frame_id = "base_link";
    auto& pose = odom.pose.pose;
    pose.position.x = q[0];
    pose.position.y = q[1];
    pose.position.z = q[2];
    pose.orientation.w = q[3];
    pose.orientation.x = q[4];
    pose.orientation.y = q[5];
    pose.orientation.z = q[6];
    auto& twist = odom.twist.twist;
    twist.linear.x = local[0];
    twist.linear.y = local[1];
    twist.linear.z = local[2];
    twist.angular.x = v[3];
    twist.angular.y = v[4];
    twist.angular.z = v[5];
    return odom;
  }

  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model_{nullptr, mj_deleteModel};
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data_{nullptr, mj_deleteData};
  int base_position_{}, base_velocity_{};
  std::array<Axis, 8> axes_{};
  std::optional<haru27_sim::MujocoOdometry> encoders_;
  haru27_sim::PoseSource source_;
  haru27_navigation::drive::Supply supply_;
  Joints joints_;
  Twist command_;
  double expires_at_{};
  bool paused_{};
  std::size_t steps_{};
  rclcpp::Publisher<Clock>::SharedPtr clock_pub_;
  rclcpp::Publisher<Odom>::SharedPtr odom_pub_, truth_pub_;
  rclcpp::Publisher<Joints>::SharedPtr joints_pub_;
  rclcpp::Subscription<Twist>::SharedPtr command_sub_;
  rclcpp::Service<SetBool>::SharedPtr pause_;
  rclcpp::Service<Trigger>::SharedPtr reset_, step_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<SimNode>());
  } catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("haru27_sim"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
