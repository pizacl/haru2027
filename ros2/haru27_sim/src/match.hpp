#pragma once

#include "match_control.hpp"
#include "field_layout.hpp"
#include "grip_sensors.hpp"
#include "match_audit.hpp"
#include <haru27_perception/drop_observer.hpp>
#include "object_perception.hpp"
#include "opponent_strategy.hpp"
#include "telemetry.hpp"

#include <behaviortree_cpp/bt_factory.h>

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <optional>
#include <utility>

namespace haru27_sim {

constexpr double kPickupX = -3.012;
constexpr double kClearX = -2.303;
constexpr double kGrip = 0.530;
constexpr double kHead = 1.338;

namespace drive = haru27_navigation::drive;

inline PoseSource match_odometry() {
  const char* value = std::getenv("HARU_ODOMETRY");
  return value ? pose_source(value) : PoseSource::Iekf;
}

inline double setting(const char* key, double fallback) {
  const char* value = std::getenv(key);
  if (!value) return fallback;
  char* end;
  const double x = std::strtod(value, &end);
  require(end != value && !*end && std::isfinite(x), std::string("bad setting: ") + key);
  return x;
}

inline unsigned sensor_seed() {
  const double value = setting("HARU_SENSOR_SEED", 27);
  require(value >= 0 && value <= std::numeric_limits<unsigned>::max() &&
          value == std::floor(value), "invalid HARU_SENSOR_SEED");
  return static_cast<unsigned>(value);
}

struct Limits {
  static bool race_profile() {
    const auto profile = std::getenv("HARU_PROFILE");
    if (!profile || std::string_view(profile) == "race") return true;
    require(std::string_view(profile) == "previous", "HARU_PROFILE must be race or previous");
    return false;
  }
  bool race = race_profile();
  double lift_time = setting("HARU_LIFT_TIME", race ? .27 : .32);
  double align = setting("HARU_STEER_TOL", .35);
  double clearance = setting("HARU_PLANT_GAP", .0395);
  double lift_clearance = setting("HARU_LIFT_CLEARANCE", race ? .065 : .105);
  double basket_clearance = setting("HARU_BASKET_CLEARANCE", race ? .016 : .030);
  double speed = setting("HARU_SPEED", drive::kMaxSpeed);
  double acceleration = setting("HARU_ACCEL", 7.0);
  double jerk = setting("HARU_JERK", 70);
  double row_acceleration = setting("HARU_ROW_ACCEL", race ? 6.0 : 5.0);
  double row_jerk = setting("HARU_ROW_JERK", race ? 50 : 48);
  double carry_speed = setting("HARU_CARRY_SPEED", 3.5);
  double carry_acceleration = setting("HARU_CARRY_ACCEL", 9);
  double carry_jerk = setting("HARU_CARRY_JERK", race ? 40 : 41);
  double close_lead = setting("HARU_CLOSE_LEAD", 0.10);
};

// Human-readable permutations use lane numbers 1..4, or indices in the
// fixed list of four delivery balls. Reject repeats before the first step.
inline std::array<int, 4> ordered(const char* key, const char* fallback, std::array<int, 4> items) {
  const char* value = std::getenv(key);
  const std::string order = value ? value : fallback;
  auto sorted = order;
  std::sort(sorted.begin(), sorted.end());
  require(sorted == "1234", std::string(key) + " must be a permutation of 1234");
  const auto original = items;
  for (std::size_t i = 0; i < items.size(); ++i) items[i] = original[order[i] - '1'];
  return items;
}

class Match {
 public:
  Match(const std::string& scene, const std::string& tree, const std::string& output,
        MatchHook hook = {})
      : arena_(scene, {setting("HARU_VOLTAGE", 22.2), setting("HARU_CURRENT", 60),
                        setting("HARU_RESISTANCE", 0.010)}, match_odometry(),
               {sensor_seed(), setting("HARU_LIDAR_MASK_DEG", 0), setting("HARU_LIDAR_BIAS_MM", 0),
                setting("HARU_SENSOR_NOISE", 1)}),
        vision_(*arena_.model, sensor_seed(), setting("HARU_SENSOR_NOISE", 1)),
        grip_(*arena_.model, sensor_seed(), setting("HARU_SENSOR_NOISE", 1)),
        hook_(std::move(hook)), tree_path_(tree) {
    // The live controller has no scorer. Offline scoring can also be disabled
    // entirely, even when collecting the same sensor and actuator trace.
    if (!hook_ && setting("HARU_AUDIT", 1) != 0)
      audit_.emplace(arena_.model.get(), arena_.data.get(), output);
    else
      require(match_odometry() != PoseSource::GroundTruth, "sensor-only run needs estimated odometry");
    if (!output.empty()) {
      std::filesystem::create_directories(output);
      telemetry_.open(output, arena_.odometry());
      targets_.open(output + "/targets.csv");
      require(targets_.good(), "cannot create RGB-D log");
      targets_ << "time_s,kind,slot,x_m,y_m,support\n";
      sensors_.open(output + "/sensor_events.csv");
      drops_.open(output + "/drops.csv");
      require(sensors_ && drops_, "cannot create onboard observation logs");
      sensors_ << "time_s,event,lane,camp,lifts,completed,left_n,right_n,load_n,lift_mm\n";
      drops_ << "time_s,target,red_pixels,rim_sectors,red_top_m,rim_m,jaws_open,accepted\n";
      if (setting("HARU_RECORD_COMMANDS", 0) == 1) {
        commands_.open(output + "/commands.csv");
        require(commands_.good(), "cannot record commands");
        commands_ << std::setprecision(17) << "time_s";
        for (int i = 0; i < arena_.model->nu; ++i)
          commands_ << ',' << mj_id2name(arena_.model.get(), mjOBJ_ACTUATOR, i);
        commands_ << '\n';
      }
      if (setting("HARU_RECORD_SCANS", 0) == 1) {
        require(arena_.odometry().fusion().has_value(), "recording scans requires iEKF");
        arena_.record_scans(output + "/points.bin");
        const auto& sensors = arena_.odometry().fusion()->config();
        std::ofstream metadata(output + "/scan_config.csv");
        metadata << "seed,mask_deg,range_bias_mm\n" << sensors.seed << ','
                 << sensors.mask_deg << ',' << sensors.range_bias_mm << '\n';
        require(metadata.good(), "cannot write LiDAR configuration");
        record_scans_ = true;
      }
    }
    require(limits_.speed <= drive::kMaxSpeed && limits_.carry_speed <= drive::kMaxSpeed,
            "drive speed above limit");
    require(limits_.close_lead >= 0 && limits_.close_lead <= 0.16,
            "invalid pneumatic advance");
    require(limits_.align > 0 && limits_.align <= 1.57 &&
            limits_.clearance >= .0395 && limits_.clearance <= .060,
            "invalid wheel alignment tolerance or plant clearance");
    require(limits_.lift_time >= .22 && limits_.lift_time <= .6 &&
            limits_.lift_clearance >= .050 && limits_.lift_clearance <= .2 &&
            limits_.basket_clearance >= .012 && limits_.basket_clearance <= .031,
            "invalid lifting settings");
    const auto mass = arena_.model->body_subtreemass[arena_.id(mjOBJ_BODY, "base_link")];
    std::cout << std::fixed << std::setprecision(4) << "robot_kg=" << mass << '\n';
    register_tree();
  }

  MatchView view() const {
    // Nested motions use short log names. Preserve the enclosing BT action for the operator.
    const bool interrupted = stage_ == "manual" || stage_ == "recover";
    return {arena_.pose(), cleared_at_ > 0 ? cleared_at_ : now(), camp_, completed_,
            interrupted || bt_node_.empty() ? stage_ : bt_node_, lane_};
  }

  void run() {
    // Approach the central column from the start side. Cross it with the two
    // tyre tracks between plants. Once across, the whole row can be bypassed.
    std::array<int, 8> order{100, 102, 98, 104};
    const auto supplies = ordered("HARU_SUPPLIES", "3214", {106, 108, 96, 94});
    std::copy(supplies.begin(), supplies.end(), order.begin() + 4);
    const auto lanes = ordered("HARU_LANES", "4321", {0, 1, 2, 3});
    // Same stationary 20 ms as the offline run. Prime the first LiDAR sweep
    // before waiting for operator input, without starting a mechanism motion.
    for (int i = 0; i < 10; ++i) advance({}, {});
    if (hook_) {
      intervene();
      authorized_ = true;
    }
    scan_plants();
    select_supply(order.front());
    start_reach(pickup_reach(), 0.38);
    go("start", {{kPickupX, supply_.y, 0}});
    for (int i = 0; i < 8; ++i) {
      if (i < 7) next_supply_ = order[i + 1];
      pickup();
      const double row_y = arena_.pose().y;
      std::vector<Pose> route;
      if (std::abs(row_y) > 0.01) route.push_back({kPickupX, 0, 0});
      route.push_back({kClearX, 0, 0});
      if (i < 4) {
        start_reach(i % 2 ? 0.327 : 0.245, 0.30);
        go("cross_row", route);
        release();
        return_to_supply(false);
        require(camp_ == i + 1, "camp storage failed");
      } else {
        start_reach(kGrip - 0.30, 0.30);
        dispatch(lanes, route);
        require(completed_ == i - 3, "failed placement");
        done_mask_ |= 1u << lane_;
        bt_node_.clear();
      }
    }
    require(completed_ == 4 && done_mask_ == 15 && clear_of_head() && cleared_at_ > 0,
            "estimated withdrawal incomplete");
    stage_ = "possession";
    event("stopped");
  }

  // Called only by the batch runner, after run() has issued its last command.
  void evaluate() const {
    if (audit_) audit_->finish();
    else std::cout << "SENSOR_COMPLETE time_s=" << cleared_at_ << " camp=" << camp_
                   << " lifts=" << lifts_ << " fronts=" << completed_;
    std::cout << " sensor_clear_s=" << cleared_at_ << " stop_s=" << now()
              << " max_error_mm=" << telemetry_.max_error_mm() << " goals=" << goals_count_
              << " observations=" << observations_ << " reroutes=" << reroutes_
              << " wait_s=" << wait_seconds_ << " lanes=" << deliveries_;
    telemetry_.report(std::cout);
    std::cout << std::endl;
  }

  void report() const {
    const auto p = arena_.pose();
    std::cerr << "stage=" << stage_ << " t=" << now() << " pose=" << p.x << ',' << p.y
              << ',' << p.yaw << " camp=" << camp_ << " lifts=" << lifts_;
    std::cerr << " target=" << supply_.x << ',' << supply_.y;
    std::cerr << std::endl;
  }

 private:
  double now() const { return arena_.data->time; }

  struct Ramp {
    double from{}, to{}, start{}, duration{};
    void apply(double time, double& ctrl) {
      if (duration == 0) return;
      const double t = std::min(1.0, (time - start) / duration);
      ctrl = from + (to - from) * 0.5 * (1 - std::cos(3.141592653589793 * t));
      if (t >= 1) duration = 0;
    }
  };

  void start_reach(double target, double seconds) {
    reach_ = {arena_.motor("reach_cmd"), target, now(), seconds};
  }

  void start_lift(double target, double seconds) {
    lift_ = {arena_.motor("elevator_cmd"), target, now(), seconds};
  }

  MatchInput input() const {
    for (;;) {
      const auto in = hook_(view());
      if (in.mode == MatchInput::Reset) throw ResetMatch{};
      // The caller handles wall-clock pacing. Hold changes no simulated state.
      if (in.mode != MatchInput::Hold) return in;
    }
  }

  static bool near(Pose a, Pose b, double distance, double angle) {
    return std::hypot(a.x - b.x, a.y - b.y) < distance &&
           std::abs(std::remainder(a.yaw - b.yaw, 6.283185307179586)) < angle;
  }

  // Suspend the caller's BT stack and ramp clocks while continuing to step
  // the same physical scene, estimator and competition clock.
  bool intervene() {
    auto in = input();
    if (in.mode == MatchInput::Auto) return false;

    const auto stage = stage_;
    const double suspended = now();
    std::vector<Pose> trail{arena_.pose()};
    std::optional<Motion> recovery;
    double started = now();
    Velocity command{};
    int ticks = 0;
    for (;;) {
      const auto p = arena_.pose();
      if (in.mode == MatchInput::Manual) {
        stage_ = "manual";
        recovery.reset();
        // Record the driven path so a turn around a rail is not replaced
        // with a single straight return through the rail.
        if (!near(p, trail.back(), 0.25, 0.35)) trail.push_back(p);
        const auto& v = in.body;
        require(std::isfinite(v.vx) && std::isfinite(v.vy) && std::isfinite(v.w),
                "invalid manual velocity");
        const double c = std::cos(p.yaw), s = std::sin(p.yaw);
        advance({c * v.vx - s * v.vy, s * v.vx + c * v.vy, v.w}, {});
        started = now();
      } else {
        stage_ = "recover";
        if (!recovery && !arena_.stopped()) {
          require(now() - started < 2.0, "could not brake after manual drive");
          advance({}, {});
        } else {
          if ((!recovery || now() - started >= recovery->duration()) && arena_.stopped() &&
              near(p, trail.back(), 0.001, 0.001)) {
            trail.pop_back();
            if (trail.empty()) break;
            recovery.reset();
          }
          if (!recovery) {
            recovery.emplace().plan(p, trail.back(), 1.0, 2.0);
            started = now();
            ticks = 0;
          }
          const double elapsed = now() - started;
          require(elapsed <= recovery->duration() + 3.0,
                  "could not return to interrupted pose after manual drive");
          if (ticks++ % 5 == 0) command = recovery->update(elapsed, p, arena_.velocity());
          advance(command, {});
        }
      }
      in = input();
    }
    const double paused = now() - suspended;
    reach_.start += paused;
    lift_.start += paused;
    stage_ = stage;
    return true;
  }

  // A false result means a manual excursion ended. The current automatic
  // command was discarded; the caller must reevaluate its action or plan.
  bool tick(Velocity command = {}, Velocity preview = {}) {
    if (hook_ && !std::exchange(authorized_, false) && intervene()) {
      authorized_ = true;
      return false;
    }
    reach_.apply(now() + 0.002, arena_.motor("reach_cmd"));
    lift_.apply(now() + 0.002, arena_.motor("elevator_cmd"));
    advance(command, preview);
    return true;
  }

  void advance(Velocity command, Velocity preview) {
    // mj_step integrates qpos but leaves camera transforms at step start.
    camera_pose_ = arena_.pose();
    const auto issued = now();
    arena_.advance(command, preview);
    grip_.update(*arena_.data);
    if (drop_ && now()+1e-8 >= next_drop_) observe_release();
    if (carrying_)
      require(grip_.airborne(), "lost grip during carry");
    if (commands_.is_open()) {
      commands_ << issued;
      for (int i = 0; i < arena_.model->nu; ++i) commands_ << ',' << arena_.data->ctrl[i];
      commands_ << '\n';
    }
    if (completed_ == 4 && cleared_at_ == 0 && clear_of_head()) {
      cleared_at_ = now();
      event("clear");
    }
    telemetry_.observe(arena_, stage_);
    if (loaded_) {
      lost_ticks_ = jaws_loaded() ? 0 : lost_ticks_ + 1;
      require(lost_ticks_ < 12, "lost supply during travel");
    }
    require(rival_.completed_valid(now(), done_mask_), "opponent retook a front");
    require(now() <= 180., "180 s timeout");
    if (audit_) {
      audit_->update(arena_.data.get(), stage_);
      if (record_scans_) {
        const auto sequence = arena_.odometry().fusion()->report().sequence;
        if (sequence != last_scan_) {
          audit_->scan_frame(arena_.data.get(), stage_);
          last_scan_ = sequence;
        }
      }
    }
  }

  void event(const char* label, bool camp = false) {
    if (!sensors_.is_open()) return;
    const auto& g = grip_.sample();
    sensors_ << now() << ',' << label << ',' << (camp ? 0 : lane_+1)
             << ',' << camp_ << ',' << lifts_ << ',' << completed_ << ',' << g.left_n
             << ',' << g.right_n << ',' << g.load_n << ',' << g.lift_m*1000 << '\n';
  }

  // Kinematic envelope in the surveyed field, using odometry and linear
  // encoders. Reserve 5 mm beyond the 151 mm worst-case polygon radius.
  bool in_head() const {
    const auto p = arena_.pose();
    const double reach = .230 + arena_.joint("gripper_reach");
    const double x = p.x + reach*std::cos(p.yaw), y = p.y + reach*std::sin(p.yaw);
    return std::abs(x-kHead) <= .006 &&
           std::abs(y-lane_center(arena_.model.get(),lane_)) <= .325;
  }

  bool clear_of_head() const {
    const auto p = arena_.pose();
    const double leading = std::max({.320, .322+arena_.joint("reach"),
                                    .300+arena_.joint("gripper_reach")});
    return std::abs(p.yaw) < .05 &&
           p.x + leading + .35*std::abs(std::sin(p.yaw)) < 1.076;
  }

  void hold(double seconds) {
    const int n = static_cast<int>(std::lround(seconds / 0.002));
    for (int i = 0; i < n;) {
      if (tick()) ++i;
    }
  }

  template <typename Predicate>
  void await_state(const char* error, Predicate ready, int consecutive = 4, Velocity aim = {}) {
    int stable = 0;
    for (int k = 0; k < 300;) {
      if (!tick({}, aim)) {
        stable = 0;
        continue;
      }
      ++k;
      stable = ready() ? stable + 1 : 0;
      if (stable >= consecutive) return;
    }
    throw std::runtime_error(error);
  }

  double rate(const std::string& joint) const {
    return arena_.data->qvel[arena_.model->jnt_dofadr[arena_.id(mjOBJ_JOINT, joint)]];
  }

  double plan(Motion& motion, const std::vector<Pose>& route, double vmax, double amax,
              double jmax) const {
    const auto wall_start = std::chrono::steady_clock::now();
    std::vector<std::array<double, 2>> obstacles;
    // The six rear plants are outside the camera. Reserve their fixed
    // footprints, and reserve an unobserved plant rather than assuming it empty.
    for (double x : {-3.312, -3.012, -2.712})
      for (double y : {-.6, .6}) obstacles.push_back({x, y});
    for (int i = 0; i < 9; ++i) {
      if (picked_[i]) continue;
      const auto& b = plants_[i];
      obstacles.push_back(b ? std::array{b->x, b->y} : std::array{-2.412, .15*(i-4)});
    }
    motion.plan_route(arena_.pose(), route, vmax, amax, [&](double px, double py, double vx, double vy) {
      // Body clearance around camp, timber and the narrow gap through the row.
      if (px > -1.890 && std::abs(py - lane_y_) > 0.155) return false;
      if (px > -2.205 && std::abs(py) < 0.46) return false;
      if (px > -2.08) return true;
      // Tire rectangle against a ball enlarged by 7 mm for tracking error.
      const double speed = std::hypot(vx, vy);
      const double c = speed > 1e-6 ? vx/speed : 1, s = speed > 1e-6 ? vy/speed : 0;
      for (auto [bx, by] : obstacles) {
        const double dx = bx - px - std::copysign(0.21, bx - px);
        const double dy = by - py - std::copysign(0.21, by - py);
        if (std::abs(dx) > 0.092 || std::abs(dy) > 0.092) continue;
        const double a = std::max(0.0, std::abs(c*dx + s*dy) - 0.05);
        const double b = std::max(0.0, std::abs(c*dy - s*dx) - 0.0125);
        if (a*a + b*b < limits_.clearance*limits_.clearance) return false;
      }
      return true;
    }, jmax);
    return std::chrono::duration<double, std::micro>(
        std::chrono::steady_clock::now() - wall_start).count();
  }

  bool go(const std::string& name, const std::vector<Pose>& route) {
    stage_ = name;
    const bool carry = name == "carry";
    const double vmax = carry ? limits_.carry_speed : limits_.speed;
    const bool row = name == "cross_row" || name == "return_row" || name == "start";
    const double amax = carry ? limits_.carry_acceleration :
                        row ? limits_.row_acceleration : limits_.acceleration;
    const double jmax = carry ? limits_.carry_jerk : row ? limits_.row_jerk : limits_.jerk;
    bool descend = route.back().x == kPickupX;
    bool hold_open = false;
    double x = route.back().x, y = route.back().y;
    double correction_start = -1., next_snapshot = 0.;
    Motion motion;
    auto remaining = route;
    const auto replan = [&] { return plan(motion, remaining, vmax, amax, jmax); };
    double micros = replan();
    std::cout << "plan_us=" << micros << " ";
    // Use the remaining lift time to align the modules under a stationary chassis.
    if (!loaded_ && (name == "cross_row" || name == "approach")) {
      stage_ = "pickup";
      await_state("supply not lifted", [&] {
        return arena_.joint("elevator") + .1925 > limits_.lift_clearance && jaws_loaded();
      }, 4, motion.tangent(0.040));
      loaded_ = true;
      lost_ticks_ = 0;
      picked_[plant_index_] = true;
      stage_ = name;
    }
    // A sharp change of travel direction can leave the four modules on
    // different sides of the 90-degree steering flip. Align before accelerating.
    const auto heading = motion.tangent(.05);
    if (std::hypot(heading.vx, heading.vy) > .001) {
      const double angle = std::atan2(heading.vy, heading.vx);
      for (int steps = 0; steps < 100; ++steps) {
        double worst = 0.;
        for (const char* wheel : {"fl_steer", "fr_steer", "rl_steer", "rr_steer"})
          worst = std::max(worst, std::abs(std::remainder(
              arena_.joint(wheel) + arena_.pose().yaw - angle, 3.141592653589793)));
        if (worst < limits_.align) break;
        tick({}, heading);
      }
    }
    const double start = now();
    double plan_start = start;
    for (;;) {
      const auto p = arena_.pose();
      const double elapsed = now() - plan_start;
      if (name == "approach") {
        if (rival_.blocked(now(), lane_)) return false;
        if (correction_start < 0 && p.x >= -1.38 && elapsed >= next_snapshot) {
          next_snapshot = elapsed + .035;
          const auto obs = vision_.front(*arena_.data, camera_pose_, lane_y_);
          if (obs && std::abs(obs->x) < .035 && std::abs(obs->y - lane_y_) < .035) {
            log_target("front", lane_ + 1, *obs);
            x = corrected(obs->x, 0.) - kGrip;
            y = lane_y_ = corrected(obs->y, lane_y_);
            correction_start = elapsed;
          } else if (p.x > -.99) {
            return false;  // No unobserved grasp.
          }
        }
      }
      if (elapsed >= motion.duration() && std::hypot(x - p.x, y - p.y) < 0.0015 &&
          std::abs(std::remainder(p.yaw - route.back().yaw, 6.283185307179586)) < 0.0015 &&
          arena_.stopped()) break;
      if (elapsed > motion.duration() + 3.0) throw std::runtime_error("motion did not settle");
      if (descend && motion.duration() - elapsed <= 0.34) {
        start_lift(-0.158, 0.32);
        descend = false;
      }
      if (name == "approach" && std::abs(p.y - lane_y_) < 0.30) {
        arena_.motor("gripper_reach_cmd") = 0.30;
        // Take up free stroke during final braking. The BT checks the actual
        // grasp after stopping. Never drag a grounded basket into alignment.
        // If settling takes longer than expected, reopen while there is
        // still free travel for valve delay. Only GraspFront may retry.
        if (arena_.motor("gripper_left_cmd") > 0 &&
            std::max(arena_.joint("gripper_left"), arena_.joint("gripper_right")) >= .0215 &&
            (!arena_.stopped() || std::hypot(x-p.x, y-p.y) >= .0015 || std::abs(p.yaw) >= .0015)) {
          hold_open = true;
          arena_.motor("gripper_left_cmd") = arena_.motor("gripper_right_cmd") = 0;
        }
        if (!hold_open && !diverting_ && limits_.close_lead > 0 &&
            motion.duration() - elapsed <= limits_.close_lead &&
            std::abs(x - p.x) < 0.035 && std::abs(p.y - lane_y_) < 0.004 &&
            arena_.joint("gripper_reach") > 0.298 && correction_start >= 0 &&
            camp_ > lifts_ && holding()) {
          close_front();
        }
      }
      // Shift the final aim gradually in the moving reference frame. Do not
      // restart a zero-velocity trajectory in the middle of the approach.
      auto tracked = p;
      auto velocity = arena_.velocity();
      if (correction_start >= 0) {
        const double u = std::clamp((elapsed - correction_start) / .24, 0., 1.);
        const double blend = u*u*(3.-2.*u), rate = 6.*u*(1.-u)/.24;
        const double dx = x-remaining.back().x, dy = y-remaining.back().y;
        tracked.x -= blend*dx;
        tracked.y -= blend*dy;
        velocity.vx -= rate*dx;
        velocity.vy -= rate*dy;
      }
      auto cmd = motion.update(elapsed, tracked, velocity);
      if (name == "approach" && elapsed >= motion.duration() &&
          arena_.motor("gripper_left_cmd") > 0) {
        // Once the jaws are closing, a millimetre-scale position correction
        // must not accelerate back through the 12 mm/s contact threshold.
        const double scale = std::max(1., std::hypot(cmd.vx, cmd.vy) / .009);
        cmd.vx /= scale;
        cmd.vy /= scale;
      }
      for (int k = 0; k < 5; ++k) {
        const auto a = motion.tangent(elapsed + 0.01);
        auto aim = motion.tangent(elapsed + 0.040 + k * 0.002);
        aim.vx += cmd.vx - a.vx;
        aim.vy += cmd.vy - a.vy;
        aim.w += cmd.w - a.w;
        if (!tick(cmd, elapsed < motion.duration() - 0.10 ? aim : Velocity{})) {
          // Recovery stopped at the interruption point. Rebuild the rest-to-rest
          // reference against current obstacles and discard the old MPC state.
          if (name == "approach" && correction_start >= 0) {
            remaining = {{x, y, 0}};
            correction_start = 0.;
          }
          micros += replan();
          plan_start = now();
          break;
        }
        if (name == "approach" && grip_.touching())
          require(arena_.stopped(), "front contact before stop");
      }
    }
    if (name == "approach" && (correction_start < 0 || rival_.blocked(now(), lane_)))
      return false;
    hold(0.004);
    // A scan can arrive during the short hold. Recheck the same bounds
    // after a transient velocity correction, before authorizing the BT.
    const auto settled = [&] {
      const auto p = arena_.pose();
      if (name == "approach" && grip_.touching())
        require(arena_.stopped(), "front contact before stop");
      return std::hypot(x-p.x, y-p.y) < .003 && std::abs(p.yaw) < .004 && arena_.stopped();
    };
    if (!settled()) await_state("estimated position drift", settled, 2);
    telemetry_.goal(arena_, name, start, motion.duration(), x, y, micros);
    ++goals_count_;
    return true;
  }

  bool jaws_loaded() const {
    for (const char* side : {"ball_left", "ball_right"}) {
      const double q = arena_.joint(side);
      if (q < .021 || q > .0266) return false;
    }
    return true;
  }

  bool holding() const {
    return loaded_ && jaws_loaded() && arena_.joint("elevator") + .1925 > .39;
  }

  void log_target(const char* kind, int slot, const ObjectXY& p) {
    ++observations_;
    if (targets_.is_open()) targets_ << now() << ',' << kind << ',' << slot << ','
                                    << p.x << ',' << p.y << ',' << p.support << '\n';
  }

  // Snap sub-millimetre displacements to the surveyed registration mark.
  static double corrected(double measured, double mark) {
    return std::abs(measured-mark) < .001 ? mark : measured;
  }

  void scan_plants() {
    for (const auto& p : vision_.balls(*arena_.data, camera_pose_)) {
      const int i = static_cast<int>(std::lround(p.y/.15)) + 4;
      if (i < 0 || i >= 9 || std::abs(p.x+2.412) > .035 ||
          std::abs(p.y-.15*(i-4)) > .035) continue;
      if (!plants_[i] || plants_[i]->support < p.support) {
        plants_[i] = ObjectXY{corrected(p.x,-2.412), corrected(p.y,.15*(i-4)), p.support};
        log_target("ball", 92 + 2*i, p);
      }
    }
  }

  double pickup_reach() const { return supply_.x - kPickupX - .30; }

  void dispatch(const std::array<int,4>& lanes, std::vector<Pose> route) {
    diverting_ = false;
    for (;;) {
      const int lane = rival_.choose(now(), lanes, done_mask_, camp_-lifts_);
      if (lane == OpponentStrategy::Wait) {
        stage_ = "wait_opponent";
        hold(.05);
        wait_seconds_ += .05;
        continue;
      }
      require(lane >= 0, rival_.reason());
      lane_ = lane;
      lane_y_ = lane_center(arena_.model.get(), lane);
      route.push_back({kClearX, lane_y_, 0});
      if (diverting_) {
        go("reroute", route);
        route.clear();
      }
      route.push_back({-kGrip, lane_y_, 0});
      std::cout << "dispatch_s=" << now() << " lane=" << lane + 1 << std::endl;
      if (go("approach", route) && !rival_.blocked(now(), lane_)) {
        auto tree = factory_.createTreeFromFile(tree_path_);
        const auto status = tree.tickOnce();
        if (status == BT::NodeStatus::SUCCESS) {
          deliveries_ += char('1' + lane);
          return;
        }
        require(bt_node_ == "GraspFront" && !grip_.airborne(), "failed delivery: " + stage_);
      }
      ++reroutes_;
      diverting_ = true;
      bt_node_.clear();
      stage_ = "withdraw";
      arena_.motor("gripper_left_cmd") = arena_.motor("gripper_right_cmd") = 0;
      arena_.motor("gripper_reach_cmd") = 0;
      // Decelerate along the measured heading before reversing out of the
      // trench. A step straight to zero can saturate all four drives.
      auto brake = arena_.velocity();
      for (int i = 0; i < 400 && !arena_.stopped(); ++i) {
        const double v = std::hypot(brake.vx, brake.vy);
        const double scale = v > .016 ? (v - .016) / v : 0.;
        brake = {brake.vx*scale, brake.vy*scale, 0.};
        if (!tick(brake)) brake = arena_.velocity();
      }
      await_state("cannot stop to withdraw", [&] { return arena_.stopped(); });
      rival_.cooldown(now(), lane, 2.5);
      const auto p = arena_.pose();
      route.clear();
      if (p.x > kClearX + .01) {
        go("withdraw", {{kClearX, p.y, 0}});
      } else if (p.x < kClearX - .01) {
        if (p.x < -2.6) route.push_back({kPickupX, 0, 0});
        route.push_back({kClearX, 0, 0});
      }
    }
  }

  void close_front() {
    arena_.motor("gripper_left_cmd") = arena_.motor("gripper_right_cmd") = 1;
  }

  void select_supply(int number) {
    plant_index_ = (number - 92)/2;
    for (int attempt = 0; !plants_.at(plant_index_) && attempt < 2; ++attempt) {
      hold(.034);
      scan_plants();
    }
    require(plants_.at(plant_index_).has_value(), "no RGB-D observation for supply " +
                                                    std::to_string(number));
    supply_ = *plants_[plant_index_];
  }

  void return_to_supply(bool from_lane) {
    select_supply(next_supply_);
    std::vector<Pose> route;
    if (from_lane) {
      route.push_back({kClearX, lane_y_, 0});
      route.push_back({kClearX, 0, 0});
    }
    route.push_back({kPickupX, 0, 0});
    route.push_back({kPickupX, supply_.y, 0});
    start_reach(pickup_reach(), 0.32);
    go(from_lane ? "retreat" : "return_row", route);
  }

  void pickup() {
    require(!drop_, "previous storage unconfirmed");
    stage_ = "pickup";
    arena_.motor("reach_cmd") = supply_.x - arena_.pose().x - 0.30;
    await_state("elevator not down", [&] {
      return lift_.duration == 0 && std::abs(rate("elevator")) < 0.10;
    });
    const auto pose = arena_.pose();
    const double reach = .30 + arena_.joint("reach");
    require(std::hypot(pose.x + std::cos(pose.yaw)*reach - supply_.x,
                       pose.y + std::sin(pose.yaw)*reach - supply_.y) < .006 &&
            std::abs(.160 + arena_.joint("elevator")) < .008, "missed supply");
    arena_.motor("ball_left_cmd") = arena_.motor("ball_right_cmd") = 1;
    await_state("supply not clamped", [&] {
      for (const char* side : {"ball_left", "ball_right"}) {
        const double q = arena_.joint(side);
        if (q < 0.022 || q > 0.0265 || std::abs(rate(side)) > 0.025) return false;
      }
      return true;
    });
    start_lift(0.240, limits_.lift_time);
  }

  void release() {
    require(holding() && arena_.stopped(), "release precondition");
    stage_ = "drop";
    arena_.motor("ball_left_cmd") = arena_.motor("ball_right_cmd") = 0;
    loaded_ = false;
    stored_ = false;
    drop_.emplace();
    next_drop_ = now();
    drop_deadline_ = now()+.48;
    observe_release();
    if (camp_ < 4) {
      // Monitor the falling ball while starting the empty return, but never
      // grant a credit (or pick another ball) without visual confirmation.
      await_state("supply did not clear jaws", [&] {
        return arena_.joint("ball_left") < .006 && arena_.joint("ball_right") < .006;
      });
    } else {
      await_state("front storage unconfirmed", [&] { return stored_; }, 1);
    }
  }

  // No credit from timing, a valve command or an empty gripper. Observe
  // the red surface crossing the visible rim in consecutive 50 Hz images.
  void observe_release() {
    const bool camp = camp_ < 4;
    require(now() < drop_deadline_, "storage unconfirmed by hand RGB-D");
    next_drop_ = now()+.020;
    const auto p = arena_.pose();
    const double hand = .300 + arena_.joint("reach");
    const double dx = -1.713 - p.x;
    const double cx = camp ? dx*std::cos(p.yaw) - p.y*std::sin(p.yaw) - hand
                           : .230 + arena_.joint("gripper_reach") - hand;
    const double cy = camp ? -dx*std::sin(p.yaw) - p.y*std::cos(p.yaw) : 0.;
    const double rim = camp ? .350 : .350 + arena_.joint("gripper_lift") - .005;
    const auto image = vision_.hand(*arena_.data);
    const auto f = haru27_perception::observe_drop(image.view(),cx,cy,rim);
    const bool open = arena_.joint("ball_left") < .006 && arena_.joint("ball_right") < .006;
    stored_ = drop_->update(f, rim, now(), open);
    if (drops_.is_open())
      drops_ << now() << ',' << (camp ? 0 : lane_+1) << ',' << f.red << ',' << f.sectors
             << ',' << f.top << ',' << rim << ',' << open << ',' << stored_ << '\n';
    if (stored_) {
      if (camp) ++camp_;
      event(camp ? "camp_stored" : "front_stored", camp);
      drop_.reset();
    }
  }

  void register_tree() {
    using BT::NodeStatus;
    auto check = [this](const char* name, auto fn) {
      factory_.registerSimpleCondition(name, [this, name, fn](BT::TreeNode&) {
        bt_node_ = stage_ = name;
        return fn() ? NodeStatus::SUCCESS : NodeStatus::FAILURE;
      });
    };
    // Each blocking action advances the same fixed-step world. No wall sleeps
    // and no competition state is written by a BT action.
    auto act = [this](const char* name, auto fn) {
      factory_.registerSimpleAction(name, [this, name, fn](BT::TreeNode&) {
        bt_node_ = stage_ = name;
        failed_grasp_ = false;
        fn();
        return failed_grasp_ ? NodeStatus::FAILURE : NodeStatus::SUCCESS;
      });
    };
    check("HasLiftCredit", [this] { return camp_ > lifts_; });
    check("TrenchAvailable", [this] { return !rival_.blocked(now(), lane_) && !grip_.airborne(); });
    check("HoldingOwnSupply", [this] { return holding(); });
    act("GraspFront", [this] {
      require(arena_.joint("gripper_reach") > 0.298, "gripper not extended");
      grip_.begin_grasp();
      close_front();
      for (int i = 0; i < 300;) {
        if (rival_.blocked(now(), lane_)) break;
        if (!tick()) { grip_.begin_grasp(); continue; }
        ++i;
        if (grip_.clamped()) { event("grasp"); return; }
      }
      failed_grasp_ = true;
    });
    act("LiftFront", [this] {
      arena_.motor("gripper_lift_cmd") = 0.035;
      await_state("front not lifted", [&] {
        return arena_.joint("gripper_lift") > limits_.basket_clearance && grip_.airborne();
      });
      carrying_ = true;
      ++lifts_;
      event("lift");
    });
    act("CarryToOpponentHead", [this] {
      go("carry", {{kHead - kGrip, lane_y_, 0}});
    });
    check("FrontFullyInsideOpponentHead", [this] { return grip_.airborne() && in_head(); });
    check("ChassisStopped", [this] { return arena_.stopped(); });
    act("DropSupplyByGravity", [this] { release(); });
    check("SupplyStored", [this] { return stored_; });
    act("LowerFront", [this] {
      // After the last drop there is no next pickup. Retract the empty hand
      // above the rim while the basket descends, clearing the inner tape.
      if (lifts_ == 4) start_reach(0, 0.45);
      carrying_ = false;
      arena_.motor("gripper_lift_cmd") = 0;
      await_state("front not grounded", [&] { return grip_.grounded(); }, 1);
      event("land");
    });
    check("FrontGrounded", [this] { return grip_.grounded() && in_head(); });
    act("ReleaseFront", [this] {
      arena_.motor("gripper_left_cmd") = arena_.motor("gripper_right_cmd") = 0;
      await_state("front not released", [&] { return grip_.released(); }, 1);
      require(stored_ && in_head(), "placement outside head");
      ++completed_;
      event("released");
      arena_.motor("gripper_reach_cmd") = 0;
    });
    act("RetreatFromHead", [this] {
      // Retract the open jaws while reversing. Only the final trip stops near the head.
      if (lifts_ == 4) go("retreat", {{0.54, lane_y_, 0}});
      else return_to_supply(true);
    });
  }

  Arena arena_;
  ObjectPerception vision_;
  Pose camera_pose_{};
  OpponentStrategy rival_;
  Telemetry telemetry_{arena_};
  GripSensors grip_;
  std::optional<MatchAudit> audit_;
  int camp_{}, lifts_{}, completed_{};
  bool stored_{}, record_scans_{}, carrying_{};
  std::optional<haru27_perception::DropObserver> drop_;
  double next_drop_{}, drop_deadline_{};
  BT::BehaviorTreeFactory factory_;
  MatchHook hook_;
  bool authorized_{};
  std::string tree_path_, stage_ = "initial", bt_node_;
  std::ofstream sensors_, drops_, commands_;
  unsigned last_scan_{};
  Limits limits_;
  Ramp reach_, lift_;
  bool loaded_ = false;
  int goals_count_ = 0;
  int lane_ = 0, plant_index_ = 0, lost_ticks_ = 0;
  std::array<std::optional<ObjectXY>,9> plants_{};
  std::array<bool,9> picked_{};
  ObjectXY supply_{};
  std::ofstream targets_;
  unsigned observations_{}, done_mask_{}, reroutes_{};
  std::string deliveries_;
  bool failed_grasp_{}, diverting_{};
  double wait_seconds_{};
  int next_supply_ = -1;
  double lane_y_ = 0, cleared_at_ = 0;
};

}  // namespace haru27_sim
