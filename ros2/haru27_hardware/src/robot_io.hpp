#pragma once

#include "devices.hpp"

#include <rclcpp/rclcpp.hpp>

namespace haru27_hardware {

std::shared_ptr<rclcpp::Node> make_robot_io(const rclcpp::NodeOptions& options,
                                            std::unique_ptr<CanBus> test_bus = {});

}  // namespace haru27_hardware
