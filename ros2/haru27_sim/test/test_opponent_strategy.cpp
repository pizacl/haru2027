#include "../src/opponent_strategy.hpp"

#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

namespace {
using Strategy = haru27_sim::OpponentStrategy;
using State = Strategy::State;
constexpr std::array<int, 4> order{3, 2, 1, 0};

void check(bool ok, const std::string& message) {
  if (!ok) throw std::runtime_error(message);
}

template <typename Callback>
void invalid(Callback f) {
  try {
    f();
  } catch (const std::invalid_argument&) {
    return;
  }
  throw std::runtime_error("Expected an invalid observation or selection to be rejected");
}

void scenarios(const std::string& directory) {
  Strategy replan((directory + "/reroute.csv").c_str());
  check(replan.choose(9.74, order, 0, 4) == 3, "future observations changed the plan");
  check(replan.choose(10.1, order, 0, 4) == 2, "approaching opponent should divert first trip");
  check(replan.blocked(11, 3) && replan.blocked(13, 3), "occupied or carried front was available");
  check(replan.choose(19, order, 1u << 2, 3) == 3, "released front should be eligible again");
  check(replan.choose(26, order, 0b1100, 2) == 1, "completed lane was selected again");
  check(replan.choose(34, order, 0b1110, 1) == 0, "last incomplete lane was skipped");
  check(replan.choose(39, order, 0b1111, 0) == Strategy::Complete, "four placements expected");

  Strategy wait((directory + "/wait.csv").c_str());
  for (int i = 0; i < 30; ++i)
    check(wait.choose(10.5 + 0.05 * i, order, 0, 4) == Strategy::Wait, "entered too early");
  check(wait.choose(12, order, 0, 4) == 3, "did not resume after clearance");

  Strategy withdraw((directory + "/withdraw.csv").c_str());
  check(withdraw.choose(10.5, order, 0, 4) == 3, "must start the original approach");
  check(!withdraw.blocked(12.598, 3) && withdraw.blocked(12.6, 3), "missed in-lane withdrawal");
  check(withdraw.choose(14, order, 0, 4) == 2, "must select another lane after exiting");
  check(!withdraw.blocked(17, 3), "did not see opponent leave");

  Strategy blocked((directory + "/blocked.csv").c_str());
  check(blocked.choose(10.5, order, 0, 4) == Strategy::Wait, "premature fallback");
  check(blocked.choose(15.49, order, 0, 4) == Strategy::Wait, "wait budget too short");
  check(blocked.choose(15.5, order, 0, 4) == Strategy::Fallback &&
        !blocked.reason().empty(), "unbounded wait");

  Strategy retaken((directory + "/retaken.csv").c_str());
  check(retaken.completed_valid(19.5, 0b1000), "opponent contact alone cancels no placement");
  check(!retaken.completed_valid(20, 0b1000) && !retaken.completed_valid(24, 0b1000),
        "opponent removed a completed front");
  check(retaken.completed_valid(20, 0b0111), "unrelated lane status invalidated placements");
  check(retaken.choose(20, order, 15, 0) == Strategy::Fallback, "stale possession");
}

void tracking() {
  Strategy strategy(nullptr);
  strategy.observe(1, 3, State::Track, 3.0, -0.5);
  check(!strategy.blocked(1, 3), "track outside braking horizon");
  check(strategy.choose(1, order, 0, 4) == 2, "prefer a completely clear lane");
  check(strategy.choose(1, order, 0b0111, 1) == 3, "distant track blocked the only choice");
  check(strategy.blocked(1.12, 3), "moving footprint reached braking horizon");
  strategy.observe(2, 3, State::Track, 2.0, 3.0);
  check(strategy.blocked(2.4, 3), "outgoing track granted clearance before observation");
  strategy.observe(3, 3, State::Track, 3.0, 0);
  check(!strategy.blocked(3.5, 3) && strategy.blocked(3.51, 3), "stale track went unnoticed");
  strategy.observe(4, 3, State::HomeHead);
  check(strategy.blocked(4.2, 3), "ordinary centre pickup cannot recover from own head");
  strategy.observe(5, 3, State::Clear);
  check(!strategy.blocked(5, 3), "clear observation failed");
}

void recovery() {
  Strategy strategy(nullptr);
  check(strategy.choose(20, order, 0, 4) == 3, "solo order changed");
  strategy.cooldown(20.2, 3, 2);
  strategy.cooldown(20.3, 3, 0.2);
  check(strategy.choose(20.8, order, 0, 4) == 2, "failed grasp should give way");
  check(strategy.choose(22.2, order, 0, 4) == 3, "cooldown did not expire");
  for (int n = 1; n <= 9; ++n) {
    strategy.cooldown(22.2 + n, n % 2 + 2);
    check(strategy.choose(22.2 + n, order, 0, 4) >= 0, "another lane remains available");
  }
  check(strategy.choose(32, order, 0, 4) == Strategy::Fallback, "unbounded replanning");
  check(strategy.choose(33, order, 0b1000, 3) == 2, "delivery did not renew the budget");
  check(strategy.choose(34, order, 0b1000, 0) == Strategy::Fallback, "lift without credit");
  check(strategy.choose(174, order, 0b1100, 2) == Strategy::Fallback, "late dispatch");
  invalid([&] { strategy.observe(1, 4, State::Clear); });
  invalid([&] { strategy.cooldown(10, 1, -1); });
  invalid([&] { strategy.choose(10, {0, 0, 1, 2}, 0, 4); });
  invalid([&] { strategy.observe(1, 0, State::Track, 2, std::numeric_limits<double>::infinity()); });
  strategy.observe(2, 0, State::Occupied);
  invalid([&] { strategy.observe(2, 0, State::Clear); });
  invalid([&] { strategy.observe(1, 0, State::Clear); });
}
}  // namespace

int main(int argc, char** argv) {
  try {
    check(argc == 2, "Usage: test_opponent_strategy TEST_SCENARIO_DIRECTORY");
    scenarios(argv[1]);
    tracking();
    recovery();
    std::cout << "Opponent strategy tests passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
