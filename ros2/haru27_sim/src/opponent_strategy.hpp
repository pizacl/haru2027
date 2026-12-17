#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace haru27_sim {

// Red team. Indices are 0..3 here, 1..4 in the rulebook and observation CSV.
// A lane covers the entire path of the robot, deployed grippers and front.
class OpponentStrategy {
 public:
  static constexpr int Wait = -1, Fallback = -2, Complete = -3;
  enum class State { Clear, Track, Occupied, Carrying, HomeHead, Unknown };

  explicit OpponentStrategy(const char* path = std::getenv("HARU_OPPONENT_CSV")) {
    if (!path || !*path) return;  // The ordinary single-robot trial.
    std::ifstream file(path);
    if (!file) throw std::runtime_error(std::string("Cannot read opponent CSV: ") + path);
    load(file);
  }

  // A tracker supplies one observation for every lane its swept footprint
  // overlaps. A latched restriction needs an explicit subsequent clearance.
  void observe(double time, int lane, State state, double x = 0, double vx = 0) {
    check(time, lane);
    auto& history = lanes_[lane];
    if ((!history.empty() && time <= history.back().time) ||
        !std::isfinite(x) || !std::isfinite(vx)) {
      throw std::invalid_argument("Invalid or unordered lane observation");
    }
    history.push_back({time, state, x, vx});
  }

  // Call after an interrupted approach or a failed grasp *before* liftoff.
  // This is independent of lift credits. Never undo a referee decision.
  void cooldown(double now, int lane, double seconds = 1.0) {
    check(now, lane);
    if (!std::isfinite(seconds) || seconds < 0) throw std::invalid_argument("Invalid cooldown");
    retry_after_[lane] = std::max(retry_after_[lane], now + seconds);
  }

  // Recheck during approach and before first contact. If already inside, a
  // positive result requires immediate withdrawal, not an in-lane wait.
  bool blocked(double now, int lane) const {
    check(now, lane);
    if (now < retry_after_[lane]) return true;
    const auto* obs = latest(now, lane);
    if (!obs || obs->state == State::Clear) return false;
    if (obs->state != State::Track) return true;
    // Use the circumscribed radius of a 1 m square at any heading. Include
    // the 1.538 m far edge, 100 mm separation and a 1.2 s braking horizon.
    // An outgoing track cannot grant clearance by extrapolation alone.
    const double age = now - obs->time;
    const double nearest = obs->x + std::min(0., obs->vx) * (age + 1.2);
    return age > 0.5 || nearest <= 1.538 + std::sqrt(0.5) + 0.100;
  }

  // Check on each observation, including during other deliveries. Mere
  // contact by the opponent does not negate a completed front (R2.9-612).
  bool completed_valid(double now, unsigned done_mask) const {
    check(now, 0);
    if (done_mask > 15) throw std::invalid_argument("Invalid completed lane mask");
    for (int lane = 0; lane < 4; ++lane) {
      if (!(done_mask & (1u << lane))) continue;
      const auto* obs = latest(now, lane);
      if (obs && (obs->state == State::Carrying || obs->state == State::HomeHead)) return false;
    }
    return true;
  }

  // Called outside the trench, once per dispatch or while waiting. Only a
  // confirmed delivery changes done_mask. Repeated replans with no progress
  // share one deadline, even if the opponent keeps switching lanes.
  int choose(double now, const std::array<int, 4>& order, unsigned done_mask, int credits) {
    check(now, 0);
    unsigned seen = 0;
    for (int lane : order) {
      check(now, lane);
      seen |= 1u << lane;
    }
    if (seen != 15 || done_mask > 15) throw std::invalid_argument("Invalid lane order or mask");
    if (!completed_valid(now, done_mask)) return result(Fallback, "opponent retook a front");
    if (done_mask == 15) return result(Complete, "all fronts placed");
    if (credits <= 0) return result(Fallback, "no unused camp deposit");
    if (now >= 174.) return result(Fallback, "insufficient time to place and release");
    if (done_mask != progress_) {
      progress_ = done_mask;
      deadline_ = now + 12.;
      wait_since_ = -1;
    }
    if (now >= deadline_) return result(Fallback, "replanning time exhausted");
    if (wait_since_ >= 0 && now - wait_since_ >= 5.)
      return result(Fallback, "opponent wait limit reached");

    int distant = -1;
    for (int lane : order) {
      if ((done_mask & (1u << lane)) || blocked(now, lane)) continue;
      const auto* obs = latest(now, lane);
      if (obs && obs->state == State::Track) {
        if (distant < 0) distant = lane;
        continue;
      }
      wait_since_ = -1;
      return result(lane, "clear lane");
    }
    if (distant >= 0) {
      wait_since_ = -1;
      return result(distant, "opponent outside projected route");
    }
    if (wait_since_ < 0) wait_since_ = now;
    return result(Wait, "no safe lane");
  }

  const std::string& reason() const { return reason_; }

 private:
  struct Observation {
    double time;
    State state;
    double x, vx;
  };
  std::array<std::vector<Observation>, 4> lanes_;
  std::array<double, 4> retry_after_{};
  unsigned progress_ = 16;
  double wait_since_ = -1, deadline_ = 0;
  std::string reason_;

  static void check(double time, int lane) {
    if (!std::isfinite(time) || time < 0 || lane < 0 || lane >= 4)
      throw std::invalid_argument("Invalid match time or lane");
  }

  int result(int value, const char* reason) {
    reason_ = reason;
    return value;
  }

  // Look up by timestamp even for a preloaded replay. Future observations
  // must never influence lane selection or the decision to start waiting.
  const Observation* latest(double now, int lane) const {
    const auto& history = lanes_[lane];
    const auto end = std::upper_bound(history.begin(), history.end(), now,
        [](double time, const Observation& entry) { return time < entry.time; });
    return end == history.begin() ? nullptr : &*(end - 1);
  }

  static double number(const std::string& value) {
    char* end = nullptr;
    const double n = std::strtod(value.c_str(), &end);
    if (end == value.c_str() || *end || !std::isfinite(n))
      throw std::invalid_argument("Expected a finite number");
    return n;
  }

  void load(std::istream& file) {
    std::string row;
    int line = 0;
    bool tracking = false;
    try {
      while (std::getline(file, row)) {
        ++line;
        if (!row.empty() && row.back() == '\r') row.pop_back();
        if (line == 1) {
          tracking = row == "time_s,lane,state,x_m,vx_m_s";
          if (!tracking && row != "time_s,lane,state") throw std::invalid_argument("Bad header");
          continue;
        }
        std::vector<std::string> fields;
        for (std::size_t start = 0;;) {
          const auto comma = row.find(',', start);
          fields.push_back(row.substr(start, comma - start));
          if (comma == std::string::npos) break;
          start = comma + 1;
        }
        if (fields.size() != (tracking ? 5u : 3u) || fields[1].size() != 1 ||
            fields[1][0] < '1' || fields[1][0] > '4') {
          throw std::invalid_argument("Expected lane 1..4 and matching column count");
        }
        const int lane = fields[1][0] - '1';
        const double t = number(fields[0]);
        const auto& state = fields[2];
        if (state == "track" && tracking) {
          observe(t, lane, State::Track, number(fields[3]), number(fields[4]));
          continue;
        }
        if (tracking && (!fields[3].empty() || !fields[4].empty()))
          throw std::invalid_argument("Only track observations need position and speed");
        if (state == "clear") observe(t, lane, State::Clear);
        else if (state == "occupied") observe(t, lane, State::Occupied);
        else if (state == "carrying") observe(t, lane, State::Carrying);
        else if (state == "home_head") observe(t, lane, State::HomeHead);
        else if (state == "unknown") observe(t, lane, State::Unknown);
        else throw std::invalid_argument("Bad observation state");
      }
      if (file.bad() || line < 2) throw std::invalid_argument("Missing observations");
    } catch (const std::invalid_argument& error) {
      throw std::invalid_argument("Opponent CSV line " + std::to_string(line) + ": " + error.what());
    }
  }
};

}  // namespace haru27_sim
