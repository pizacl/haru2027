#include "match.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>

#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <chrono>
#include <cstddef>
#include <cstring>
#include <string_view>
#include <thread>

namespace haru27_sim {
namespace {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
using Packet = std::array<std::uint8_t, 4>;

// The simulation substitutes a local, unreliable packet link for the radio.
// No DDS discovery, services, or browser traffic are needed across this link.
class Radio {
 public:
  explicit Radio(const std::string& ns) {
    const auto local = address("robot" + ns);
    peer_ = address("pilot" + ns);
    fd_ = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (fd_ < 0 || bind(fd_, reinterpret_cast<const sockaddr*>(&local), length(local)) < 0) {
      if (fd_ >= 0) close(fd_);
      throw std::runtime_error("cannot open simulation radio (namespace in use?)");
    }
  }
  Radio(const Radio&) = delete;
  Radio& operator=(const Radio&) = delete;
  ~Radio() { close(fd_); }

  bool receive(Packet& p) const {
    sockaddr_un from{};
    socklen_t size = sizeof(from);
    const auto n = recvfrom(fd_, p.data(), p.size(), MSG_TRUNC,
                            reinterpret_cast<sockaddr*>(&from), &size);
    return n == static_cast<ssize_t>(p.size()) && size == length(peer_) &&
           std::memcmp(&from, &peer_, size) == 0;
  }

  void send(std::uint32_t bits) const {
    Packet p{};
    for (unsigned i = 0; i < p.size(); ++i) p[i] = bits >> (8*i);
    // Drop on a disconnected or saturated receiver, never queue retries.
    sendto(fd_, p.data(), p.size(), 0, reinterpret_cast<const sockaddr*>(&peer_), length(peer_));
  }

 private:
  static sockaddr_un address(const std::string& name) {
    sockaddr_un a{};
    a.sun_family = AF_UNIX;
    const std::string id = "haru27:" + name;
    require(id.size()+1 < sizeof(a.sun_path), "radio namespace too long");
    std::memcpy(a.sun_path+1, id.data(), id.size());
    return a;
  }
  static socklen_t length(const sockaddr_un& a) {
    return offsetof(sockaddr_un, sun_path) + 1 + std::strlen(a.sun_path+1);
  }
  int fd_;
  sockaddr_un peer_{};
};

// Keep these IDs in sync with static/protocol.js. Conditions complete within
// one BT tick, but their identifiers are useful if a check aborts the match.
constexpr std::array<std::string_view, 27> stages{
    "initial", "manual", "recover", "start", "pickup", "cross_row", "drop", "return_row",
    "approach", "HasLiftCredit", "TrenchAvailable", "HoldingOwnSupply", "GraspFront",
    "LiftFront", "CarryToOpponentHead", "FrontFullyInsideOpponentHead", "ChassisStopped",
    "DropSupplyByGravity", "SupplyStored", "LowerFront", "FrontGrounded", "ReleaseFront",
    "RetreatFromHead", "wait_opponent", "withdraw", "reroute", "possession"};

std::uint32_t status(const MatchView& v) {
  const auto it = std::find(stages.begin(), stages.end(), v.stage);
  const unsigned stage = it == stages.end() ? 31 : it - stages.begin();
  // The final stop can follow possession. Only a reset rewinds the clock.
  const double time = v.time;
  return 7u | (stage << 3) | (v.camp << 8) | (v.completed << 11)
      | (v.lane << 14) | (static_cast<std::uint32_t>(std::lround(time*100)) << 16);
}

std::uint32_t position(const Pose& p, unsigned mode) {
  auto coord = [](double metres) {
    return static_cast<std::uint32_t>(std::clamp(std::lround(metres*250)+1024, 0L, 2047L));
  };
  const auto angle = static_cast<std::uint32_t>(std::lround(p.yaw*64/3.141592653589793));
  return mode | (coord(p.x) << 3) | (coord(p.y) << 14) | ((angle & 127) << 25);
}

class LiveMatch : public rclcpp::Node {
 public:
  LiveMatch() : Node("live_match"), radio_(get_namespace()) {}

  void run() {
    using ament_index_cpp::get_package_share_directory;
    const auto scene = get_package_share_directory("haru27_sim") + "/models/match.xml";
    const auto tree = get_package_share_directory("haru27_bt") + "/trees/deliver_front.xml";
    while (rclcpp::ok()) {
      input_ = {};
      bool restarting = false;
      int terminal = 0;
      auto next_step = Clock::now();
      auto hook = [&](const MatchView& view) -> MatchInput {
        if (!rclcpp::ok()) return {MatchInput::Reset, {}};
        const auto now = Clock::now();
        receive(now);
        if (input_.mode == MatchInput::Reset) {
          restarting = true;
          return input_;
        }
        if (now >= next_frame_) {
          const unsigned mode = terminal ? terminal : static_cast<unsigned>(input_.mode);
          // One slot only. Status replaces every fourth pose, even on reset.
          radio_.send(slot_++ % 4 == 0 ? status(view) : position(view.pose, mode));
          next_frame_ = Clock::now() + 50ms;
        }
        if (terminal || input_.mode == MatchInput::Hold) {
          std::this_thread::sleep_for(2ms);
          next_step = Clock::now();
          return {};
        }
        next_step = std::max(next_step + 2ms, now - 8ms);
        std::this_thread::sleep_until(next_step);
        return input_;
      };
      Match match(scene, tree, "", hook);
      try {
        match.run();
        terminal = 4;
      } catch (const std::exception& error) {
        if (restarting || !rclcpp::ok()) continue;
        terminal = 5;
        RCLCPP_WARN(get_logger(), "Match stopped: %s", error.what());
      }
      while (rclcpp::ok() && !restarting) hook(match.view());
    }
  }

 private:
  void receive(Clock::time_point now) {
    if (now - last_command_ > 250ms) {
      armed_ = false;
      input_ = {};
    }
    Packet p;
    while (radio_.receive(p)) {
      const unsigned seq = p[0] >> 3;
      const auto mode = static_cast<MatchInput::Mode>(p[0] & 3);
      const unsigned delta = (seq - sequence_) & 31;
      if (mode == MatchInput::Hold) armed_ = true;
      else if (!armed_ || delta == 0 || delta >= 16) continue;
      sequence_ = seq;
      last_command_ = now;
      input_ = {mode, {}};
      if (mode == MatchInput::Reset) {
        armed_ = false;
        return;
      }
      if (mode == MatchInput::Manual && (p[0] & 4)) {
        const auto axis = [&](int i) { return std::max(-1., (p[i] < 128 ? p[i] : p[i]-256)/127.); };
        const double x = axis(1), y = axis(2);
        const double scale = 1.5 / std::max(1., std::hypot(x, y));
        input_.body = {x*scale, y*scale, axis(3)*2.};
      }
    }
  }

  Radio radio_;
  MatchInput input_{};
  bool armed_{};
  unsigned sequence_{}, slot_{};
  Clock::time_point next_frame_{}, last_command_{};
};
}  // namespace
}  // namespace haru27_sim

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    haru27_sim::LiveMatch node;
    node.run();
  } catch (const std::exception& error) {
    if (rclcpp::ok()) {
      std::cerr << error.what() << '\n';
      rclcpp::shutdown();
      return 1;
    }
  }
  rclcpp::shutdown();
  return 0;
}
