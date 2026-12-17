#pragma once

#include "arena.hpp"

#include <exception>
#include <functional>
#include <string>

namespace haru27_sim {

// References are borrowed from the live Match for the duration of a callback.
struct MatchView {
  Pose pose;
  double time;
  int camp, completed;
  const std::string& stage;
  int lane;
};

struct MatchInput {
  enum Mode { Hold, Manual, Auto, Reset };
  Mode mode = Hold;
  haru27_navigation::Velocity body{};
};

using MatchHook = std::function<MatchInput(const MatchView&)>;

class ResetMatch final : public std::exception {
 public:
  const char* what() const noexcept override { return "match reset requested"; }
};

}  // namespace haru27_sim
