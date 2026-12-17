#include "robot_io.hpp"

#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/u_int8.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include <cstdlib>
#include <iostream>
#include <limits>
#include <thread>

namespace {
using namespace haru27_hardware;
using namespace std::chrono_literals;
using Enable = std_srvs::srv::SetBool;
using Twist = geometry_msgs::msg::Twist;
using Byte = std_msgs::msg::UInt8;
using Odom = nav_msgs::msg::Odometry;
using Joints = sensor_msgs::msg::JointState;

void require(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}

can_frame sample(unsigned seq, unsigned index) {
  can_frame f{};
  f.can_id = 0x210 + index;
  f.can_dlc = 8;
  f.data[0] = seq;
  f.data[1] = 1;
  if (index < 4) {
    put16(f.data + 4, -1250);
    put16(f.data + 6, -1);
  } else if (index == 4) {
    put16(f.data + 4, -1580);
    f.data[6] = 125;
  } else if (index == 6) {
    put16(f.data + 4, 22000);
    put16(f.data + 6, 250);
  }
  return f;
}

void test_protocol() {
  const auto t = Time{} + 1s;
  FeedbackBatch batch(0x200);
  for (unsigned i = 0; i < 6; ++i)
    require(!batch.receive(sample(255, i), t), "incomplete snapshot accepted");
  require(!batch.receive(sample(0, 6), t), "mixed MCU sequences");
  require(!batch.receive(sample(255, 6), t), "late commit");
  for (unsigned i = 0; i < 5; ++i) batch.receive(sample(0, i), t);
  const auto m = batch.receive(sample(0, 5), t);
  require(m && m->ready && m->drive[0] == -1.25 && m->axes[1] == -.158 &&
          m->jaws[0] == .025 && m->millivolts == 22000, "feedback conversion");
  require(!batch.receive(sample(0, 6), t), "duplicate snapshot accepted");
  Interlock gate;
  auto neutral = [&] {
    gate.feedback(true, t);
    gate.pose(-3.112, 0, -kPi / 2, t);
    gate.radio({248, 0, 0, 0}, t);
    require(gate.enable(t), "fresh neutral rejected");
  };
  require(!gate.enable(t), "armed at boot");
  neutral();
  gate.radio({5, 127, 0, 0}, t);
  require(gate.command(t).vx == 1.5, "sequence wrap or stick scale");
  gate.radio({5, 0, 127, 0}, t);
  require(gate.command(t).vx == 1.5, "replayed command");
  require(gate.telemetry(false, t) == packet(1u | (246u << 3) | (1024u << 14) | (96u << 25)),
          "pose bit packing");
  gate.radio({10, 0, 0, 0}, t);
  gate.velocity(.2, 0, 0, t);
  gate.valves(15, t);
  gate.axes({.1, -.158, .3, .035}, t);
  require(gate.command(t).valves == 15, "explicit valve output");
  gate.status(0x1234011fu, t);
  require(gate.telemetry(true, t) == packet(0x1234011fu), "status word");
  require(gate.telemetry(true, t + 251ms) == packet(255), "stale scoring data");
  for (unsigned stage = 23; stage <= 26; ++stage) {
    const unsigned word = 7u | (stage << 3) | (4u << 8) | (4u << 11);
    gate.status(word, t);
    require(gate.telemetry(true, t) == packet(word), "competition progress word");
  }
  gate.status(7u | (27u << 3), t);
  require(gate.telemetry(true, t) == packet(255), "reserved stage forwarded");
  gate.radio({21, 127, 0, 0}, t);
  auto manual = gate.command(t);
  require(manual.motors && !manual.axes_enabled && !manual.valves_enabled, "stale AUTO output");
  gate.radio({25, 0, 0, 0}, t);
  require(!gate.command(t).motors, "deadman released");
  gate.check(t + 50ms);
  require(!gate.enabled(), "CAN timeout");
  neutral();
  gate.radio({2, 0, 0, 0}, t);
  gate.velocity(std::numeric_limits<double>::quiet_NaN(), 0., 0., t);
  require(!gate.enabled(), "invalid velocity");
  neutral();
  gate.radio({2, 0, 0, 0}, t);
  gate.axes({0., -.161, 0., 0.}, t);
  require(!gate.enabled(), "invalid axis accepted");
  neutral();
  gate.radio({3, 0, 0, 0}, t);
  require(!gate.enabled(), "reset did not revoke permission");
  neutral();
  gate.radio({2, 0, 0, 0}, t);
  gate.valves(1, t);
  gate.velocity(0., 0., 0., t + 99ms);
  gate.feedback(true, t + 99ms);
  gate.pose(0., 0., 0., t + 99ms);
  gate.check(t + 100ms);
  require(!gate.enabled(), "stale valves");
}

// No physical device, CAN network, or elevated permissions. The actual ROS
// node exchanges Linux can_frame datagrams and drives a real termios PTY.
void test_node(bool allow) {
  int sockets[2]{};
  checked(socketpair(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK, 0, sockets), "socketpair");
  CanBus mcu(sockets[0]);
  const int master = checked(posix_openpt(O_RDWR | O_NONBLOCK | O_NOCTTY), "PTY");
  Descriptor close_master(master);
  checked(grantpt(master), "grantpt");
  checked(unlockpt(master), "unlockpt");
  const std::string ns = "/robot_io_" + std::to_string(getpid());
  rclcpp::NodeOptions options;
  options.arguments({"--ros-args", "-r", "__ns:=" + ns});
  options.append_parameter_override("serial_device", std::string(ptsname(master)));
  if (allow) {
    options.append_parameter_override("allow_output", true);
    options.append_parameter_override("current_limit_a", 12.);
  }
  auto node = make_robot_io(options, std::make_unique<CanBus>(sockets[1]));
  auto peer = std::make_shared<rclcpp::Node>("test_peer", ns);
  auto odom = peer->create_publisher<Odom>("red/odom", 1);
  auto speed = peer->create_publisher<Twist>("red/cmd_vel", 1);
  auto valves = peer->create_publisher<Byte>("red/valve_cmd", 1);
  auto axes = peer->create_publisher<Joints>("red/axis_targets", 1);
  auto enable = peer->create_client<Enable>("red/enable");
  bool saw_joints = false;
  auto subscription = peer->create_subscription<Joints>(
      "red/joint_states", rclcpp::SensorDataQoS(), [&](const Joints& msg) {
        saw_joints = msg.position.size() == 16 && msg.name[0] == "fl_steer" &&
                     msg.position[1] == -1.25 && msg.position[9] == -.158;
      });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(peer);
  executor.add_node(node);
  unsigned frame_seq = 0, radio_seq = 0, down = 0;
  bool radio = true;
  int flags = 0, commit = -1, mask = -1, target = 0, linear = 0;
  Time next_mcu{}, next_radio{};
  const auto start = Clock::now();
  auto run = [&](std::chrono::milliseconds duration) {
    const auto until = Clock::now() + duration;
    while (Clock::now() < until) {
      auto tick = Clock::now();
      if (tick >= next_mcu) {
        for (unsigned i = 0; i < 7; ++i) mcu.send(sample(frame_seq, i));
        ++frame_seq;
        Odom o;
        o.header.stamp = peer->now();
        o.header.frame_id = "map";
        o.child_frame_id = "base_link";
        o.pose.pose.orientation.w = 1.;
        odom->publish(o);
        Twist t;
        t.linear.x = .3;
        speed->publish(t);
        Joints j;
        j.header.stamp = o.header.stamp;
        j.name = {"reach", "elevator", "gripper_reach", "gripper_lift"};
        j.position = {.24, -.15, .25, .03};
        axes->publish(j);
        Byte b;
        b.data = 3;
        valves->publish(b);
        next_mcu = tick + 10ms;
      }
      if (radio && tick >= next_radio) {
        Packet p{static_cast<std::uint8_t>((radio_seq++ << 3) | flags),
                 static_cast<std::uint8_t>(flags == 5 ? 127 : 0), 0, 0};
        require(write(master, p.data(), 4) == 4, "PTY uplink");
        next_radio = tick + 51ms;
      }
      executor.spin_some();
      can_frame f{};
      while (mcu.read_frame(f)) {
        require(f.can_dlc == 8, "CAN DLC");
        if (f.can_id == 0x200) {
          target = i16(f.data + 4);
          require(u16(f.data + 6) == 1200, "current limit");
        }
        if (f.can_id == 0x204) linear = i16(f.data + 4);
        if (f.can_id == 0x206) {
          commit = f.data[1];
          mask = f.data[2];
        }
      }
      Packet p;
      while (read(master, p.data(), 4) == 4) {
        require(((p[0] & 7) == 7) == (down % 4 == 0), "status slot cadence");
        ++down;
      }
      std::this_thread::sleep_for(1ms);
    }
  };
  run(300ms);
  require(saw_joints && commit == 0 && mask == 0, "startup or joint feedback");
  require(enable->wait_for_service(2s), "missing enable service");
  auto request = std::make_shared<Enable::Request>();
  request->data = true;
  auto reply = enable->async_send_request(request);
  run(120ms);
  require(reply.wait_for(0s) == std::future_status::ready && reply.get()->success == allow,
          "service did not respect output permission");
  flags = 2;
  run(160ms);
  if (!allow) {
    require(!commit && !mask && !target && !linear, "enabled despite default lockout");
    return;
  }
  require(commit == 7 && mask == 3 && target == 300 && linear == -1500, "AUTO targets");
  flags = 5;
  run(150ms);
  require(commit == 1 && mask == 0 && target == 1500, "manual override");
  radio = false;
  run(320ms);
  require(!commit && !mask, "radio timeout");
  radio = true;
  run(150ms);
  require(!commit && !mask, "restart without permission");
  require(down >= 19 && (down-1)*50ms <= Clock::now() - start, "serial packet rate");
  executor.remove_node(node);
  node.reset();
  can_frame stop{};
  require(mcu.read_frame(stop) && stop.can_id == 0x206 && !stop.data[1], "shutdown stop");
}
}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    test_protocol();
    test_node(false);
    test_node(true);
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
