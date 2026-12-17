#include "robot_io.hpp"

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <std_msgs/msg/u_int16.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <std_srvs/srv/set_bool.hpp>

namespace haru27_hardware {
namespace {

using Bool = std_msgs::msg::Bool;
using Byte = std_msgs::msg::UInt8;
using Word = std_msgs::msg::UInt16;
using Status = std_msgs::msg::UInt32;
using Enable = std_srvs::srv::SetBool;
using Twist = geometry_msgs::msg::Twist;
using Joints = sensor_msgs::msg::JointState;
using Odom = nav_msgs::msg::Odometry;
using namespace std::chrono_literals;

class RobotIo final : public rclcpp::Node {
 public:
  RobotIo(const rclcpp::NodeOptions& options, std::unique_ptr<CanBus> test_bus)
      : Node("robot_io", options) {
    const auto interface = declare_parameter<std::string>("can_interface", "");
    const auto serial = declare_parameter<std::string>("serial_device", "");
    const int base = declare_parameter("can_base_id", 0x200);
    allow_ = declare_parameter("allow_output", false);
    const double current = declare_parameter("current_limit_a", 0.);
    if ((!test_bus && interface.empty()) || serial.empty() || base < 1 || base > 0x7ff - 22 ||
        !(current >= (allow_ ? .01 : 0.) && current <= haru27_navigation::drive::kMaxCurrent) ||
        get_parameter("use_sim_time").as_bool())
      throw std::invalid_argument("Check can_interface, serial_device, can_base_id, "
                                  "current_limit_a and use_sim_time=false");
    base_ = base;
    current_ca_ = std::lround(current * 100.);
    batch_.emplace(base_);
    bus_ = test_bus ? std::move(test_bus) : std::make_unique<CanBus>(interface, base_);
    send({});
    serial_.emplace(serial);
    joints_ = create_publisher<Joints>("red/joint_states", rclcpp::SensorDataQoS());
    enabled_ = create_publisher<Bool>("red/io_enabled", 1);
    ready_ = create_publisher<Bool>("red/mcu_ready", 1);
    mode_ = create_publisher<Byte>("red/radio_mode", 1);
    faults_ = create_publisher<Byte>("red/mcu_fault", 1);
    valves_ = create_publisher<Byte>("red/valve_state", 1);
    pressure_ = create_publisher<Word>("red/pressure_kpa", 1);
    voltage_ = create_publisher<Word>("red/bus_mv", 1);
    odom_ = create_subscription<Odom>("red/odom", 1, [this](const Odom& m) {
      const auto& p = m.pose.pose;
      const auto& q = p.orientation;
      const auto norm = q.z*q.z + q.w*q.w;
      const auto measured = sample_time(m.header.stamp);
      if (m.header.frame_id != "map" || m.child_frame_id != "base_link" ||
          !measured || !std::isfinite(norm) || norm < 1e-8) {
        gate_.invalidate_pose();
        return;
      }
      gate_.pose(p.position.x, p.position.y, 2*std::atan2(q.z, q.w), *measured);
    });
    cmd_ = create_subscription<Twist>("red/cmd_vel", 1, [this](const Twist& t) {
      gate_.velocity(t.linear.x, t.linear.y, t.angular.z, Clock::now());
    });
    axes_ = create_subscription<Joints>("red/axis_targets", 1, [this](const Joints& m) {
      if (gate_.mode() != Auto) return;
      const auto measured = sample_time(m.header.stamp);
      if (!measured || m.position.size() != 4 ||
          m.name != std::vector<std::string>{"reach", "elevator", "gripper_reach", "gripper_lift"}) {
        gate_.disable();
        return;
      }
      Axes values;
      std::copy_n(m.position.begin(), 4, values.begin());
      gate_.axes(values, *measured);
    });
    valve_cmd_ = create_subscription<Byte>("red/valve_cmd", 1, [this](const Byte& m) {
      gate_.valves(m.data, Clock::now());
    });
    status_ = create_subscription<Status>("red/match_status", 1, [this](const Status& m) {
      gate_.status(m.data, Clock::now());
    });
    enable_ = create_service<Enable>("red/enable",
        [this](Enable::Request::SharedPtr request, Enable::Response::SharedPtr response) {
          response->success = !request->data || (allow_ && gate_.enable(Clock::now()));
          if (!request->data || !response->success) {
            gate_.disable();
            send({});
          }
          response->message = !response->success ?
              "Requires allow_output, fresh HOLD, MCU ready and odometry" :
              (gate_.enabled() ? "Enabled in HOLD" : "Outputs disabled");
        });
    timer_ = create_wall_timer(2ms, [this] { poll(); });
    RCLCPP_INFO(get_logger(), "Robot I/O started with outputs disabled");
  }

  ~RobotIo() override {
    try {
      send({});
    } catch (const std::exception& e) {
      RCLCPP_ERROR(get_logger(), "Final stop failed: %s", e.what());
    }
  }

 private:
  std::optional<Time> sample_time(const builtin_interfaces::msg::Time& stamp) {
    if (stamp.sec < 0 || stamp.nanosec >= 1000000000u) return {};
    const auto received = Clock::now();
    const auto age = now().nanoseconds() - rclcpp::Time(stamp).nanoseconds();
    if (age < 0 || age >= 100000000) return {};
    return received - std::chrono::nanoseconds(age);
  }

  template<class Msg, class Value>
  static void publish(const std::shared_ptr<rclcpp::Publisher<Msg>>& publisher, Value value) {
    Msg m;
    m.data = value;
    publisher->publish(m);
  }

  void report(const Feedback& fb) {
    steering_ = fb.steering;
    publish(faults_, fb.fault);
    publish(valves_, fb.valves);
    publish(pressure_, fb.kpa);
    publish(voltage_, fb.millivolts);
    if (!fb.ready) return;
    Joints m;
    m.header.stamp = now();
    m.name = {"fl_steer", "fl_drive", "fr_steer", "fr_drive", "rl_steer", "rl_drive",
              "rr_steer", "rr_drive", "reach", "elevator", "gripper_reach", "gripper_lift",
              "ball_left", "ball_right", "gripper_left", "gripper_right"};
    for (unsigned i = 0; i < 4; ++i) {
      m.position.push_back(fb.steering[i]);
      m.position.push_back(fb.drive[i]);
    }
    m.position.insert(m.position.end(), fb.axes.begin(), fb.axes.end());
    m.position.insert(m.position.end(), fb.jaws.begin(), fb.jaws.end());
    joints_->publish(m);
  }

  void send(const Output& request) {
    transmit([this](const can_frame& f) { bus_->send(f); },
             base_, sequence_++, request, steering_, current_ca_);
  }

  void poll() {
    const auto tick = Clock::now();
    gate_.check(tick);
    serial_->receive(gate_, tick);
    can_frame frame{};
    for (int i = 0; i < 64 && bus_->read_frame(frame); ++i) {
      if (frame.can_dlc != 8 || frame.data[1] != 1 ||
          (frame.can_id == base_ + 22 && frame.data[3] != 0)) gate_.feedback(false, tick);
      if (const auto feedback = batch_->receive(frame, tick)) {
        gate_.feedback(feedback->ready, tick);
        report(*feedback);
      }
    }
    if (tick >= next_can_) {
      send(gate_.command(Clock::now()));
      next_can_ = tick + 10ms;
    }
    if (tick >= next_radio_) {
      serial_->send(gate_.telemetry((slot_++ & 3) == 0, Clock::now()));
      next_radio_ = Clock::now() + 50ms;
      publish(enabled_, gate_.enabled());
      publish(ready_, gate_.mcu_ready(tick));
      publish(mode_, gate_.mode());
    }
  }

  bool allow_{};
  canid_t base_{};
  unsigned current_ca_{}, slot_{};
  std::uint8_t sequence_{};
  Axes steering_{};
  Time next_can_{}, next_radio_{};
  Interlock gate_;
  std::optional<FeedbackBatch> batch_;
  std::optional<Serial> serial_;
  std::unique_ptr<CanBus> bus_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Service<Enable>::SharedPtr enable_;
  rclcpp::Publisher<Joints>::SharedPtr joints_;
  rclcpp::Publisher<Bool>::SharedPtr enabled_, ready_;
  rclcpp::Publisher<Byte>::SharedPtr mode_, faults_, valves_;
  rclcpp::Publisher<Word>::SharedPtr pressure_, voltage_;
  rclcpp::Subscription<Odom>::SharedPtr odom_;
  rclcpp::Subscription<Twist>::SharedPtr cmd_;
  rclcpp::Subscription<Byte>::SharedPtr valve_cmd_;
  rclcpp::Subscription<Joints>::SharedPtr axes_;
  rclcpp::Subscription<Status>::SharedPtr status_;
};

}  // namespace

std::shared_ptr<rclcpp::Node> make_robot_io(const rclcpp::NodeOptions& options,
                                            std::unique_ptr<CanBus> test_bus) {
  return std::make_shared<RobotIo>(options, std::move(test_bus));
}

}  // namespace haru27_hardware
