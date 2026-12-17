#pragma once

#include "interlock.hpp"

#include <fcntl.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <string>
#include <system_error>

namespace haru27_hardware {

inline int checked(int result, const char* what) {
  if (result < 0) throw std::system_error(errno, std::generic_category(), what);
  return result;
}

class Descriptor {
 public:
  explicit Descriptor(int fd) : fd_(fd) {}
  Descriptor(const Descriptor&) = delete;
  Descriptor& operator=(const Descriptor&) = delete;
  ~Descriptor() { close(fd_); }

 protected:
  int fd_;
};

class CanBus final : private Descriptor {
 public:
  CanBus(const std::string& name, canid_t base)
      : Descriptor(checked(socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW),
                           "SocketCAN")) {
    sockaddr_can address{};
    address.can_family = AF_CAN;
    address.can_ifindex = if_nametoindex(name.c_str());
    if (!address.can_ifindex || name.find('\0') != std::string::npos)
      throw std::invalid_argument("Unknown can_interface");
    std::array<can_filter, 7> filters{};
    for (unsigned i = 0; i < filters.size(); ++i)
      filters[i] = {base + 16 + i, CAN_SFF_MASK | CAN_EFF_FLAG | CAN_RTR_FLAG};
    checked(setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FILTER, filters.data(), sizeof(filters)),
            "CAN filters");
    checked(bind(fd_, reinterpret_cast<sockaddr*>(&address), sizeof(address)), "CAN bind");
  }

  // Native tests exercise the same read/write paths with a socketpair.
  explicit CanBus(int connected_fd) : Descriptor(connected_fd) {}

  bool read_frame(can_frame& frame) {
    const int n = read(fd_, &frame, sizeof(frame));
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return false;
    if (checked(n, "CAN read") != CAN_MTU) throw std::runtime_error("Truncated CAN frame");
    return true;
  }

  void send(const can_frame& frame) {
    if (checked(write(fd_, &frame, sizeof(frame)), "CAN write") != CAN_MTU)
      throw std::runtime_error("Partial CAN write");
  }
};

class Serial final : private Descriptor {
 public:
  explicit Serial(const std::string& path)
      : Descriptor(checked(open(path.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC),
                           "serial_device")) {
    checked(ioctl(fd_, TIOCEXCL), "exclusive access to radio");
    termios attr{};
    checked(tcgetattr(fd_, &attr), "serial attributes");
    cfmakeraw(&attr);
    attr.c_cflag &= ~(CSTOPB | CRTSCTS);
    attr.c_cflag |= CLOCAL | CREAD;
    attr.c_cc[VMIN] = 1;
    attr.c_cc[VTIME] = 0;
    checked(cfsetspeed(&attr, B115200), "baud rate");
    checked(tcsetattr(fd_, TCSANOW, &attr), "configure radio");
    checked(tcflush(fd_, TCIOFLUSH), "flush radio");
  }

  void receive(Interlock& gate, Time now) {
    if (used_ && !fresh(now, start_, 10)) {
      used_ = 0;
      gate.disable();
    }
    std::uint8_t bytes[5];
    const int n = read(fd_, bytes, sizeof(bytes));
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) return;
    if (checked(n, "radio read") == 0) throw std::runtime_error("Radio disconnected");
    if (used_ + n > packet_.size()) {
      used_ = 0;
      gate.disable();
      checked(tcflush(fd_, TCIFLUSH), "discard ambiguous radio data");
      return;
    }
    if (!used_) start_ = now;
    std::memcpy(packet_.data() + used_, bytes, n);
    used_ += n;
    if (used_ == packet_.size()) {
      gate.radio(packet_, now);
      used_ = 0;
    }
  }

  void send(const Packet& packet) {
    if (checked(write(fd_, packet.data(), packet.size()), "radio write") != 4)
      throw std::runtime_error("Partial radio write");
  }

 private:
  Time start_{};
  std::size_t used_{};
  Packet packet_{};
};

}  // namespace haru27_hardware
