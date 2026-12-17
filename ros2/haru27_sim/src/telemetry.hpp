#pragma once

#include "arena.hpp"

#include <limits>

namespace haru27_sim {

// Observe every physics step, including those while moving the grippers.
// MuJoCo's contact geometry and the electrical setpoints refer to the
// beginning of the step. The base velocity is the integrated value at its end.
class Telemetry {
 public:
  explicit Telemetry(const Arena& arena) : base_(arena.id(mjOBJ_BODY, "base_link")) {
    int i = 0;
    for (auto name : {"fl_tire", "fr_tire", "rl_tire", "rr_tire"})
      tires_[i++] = arena.id(mjOBJ_GEOM, name);
  }

  void open(const std::string& directory, const MujocoOdometry& estimate) {
    goals_.open(directory + "/goals.csv");
    require(goals_.good(), "cannot create goals log");
    goals_ << std::setprecision(10)
           << "goal,start_s,reference_s,actual_s,target_x,target_y,x,y,yaw_rad,error_mm,plan_us\n";
    log_.open(directory + "/drive.csv");
    odometry_.open(directory + "/odometry.csv");
    wheels_.open(directory + "/wheels.csv");
    scans_.open(directory + "/scans.csv");
    std::ofstream map(directory + "/field_map.csv");
    require(log_ && odometry_ && wheels_ && scans_ && map, "cannot create telemetry files");
    if (estimate.fusion()) {
      map << std::setprecision(12);
      for (const auto& s : estimate.fusion()->walls())
        map << s.x1 << ',' << s.y1 << ',' << s.x2 << ',' << s.y2 << '\n';
    }
    for (auto* log : {&odometry_, &wheels_}) {
      *log << std::setprecision(12)
           << "time_s,stage,x_m,y_m,yaw_rad,odom_x_m,odom_y_m,odom_yaw_rad,"
              "vx_mps,vy_mps,w_rad_s,odom_vx_mps,odom_vy_mps,odom_w_rad_s,residual_mps\n";
    }
    scans_ << std::setprecision(12)
           << "start_s,reference_s,returns,inliers,iterations,rms_m,accepted,range_bias_m\n";
    log_ << "time_s,stage,speed_mps,accel_20ms_mps2,fl_A,fr_A,rl_A,rr_A,bus_A,bus_V,"
            "tilt_deg,max_tire_gap_mm\n";
  }

  void observe(const Arena& arena, const std::string& stage) {
    const auto& drives = arena.drives();
    const auto v = arena.truth_velocity();
    const auto speed = std::hypot(v.vx, v.vy);
    auto& old = history_[steps_++ % history_.size()];
    const double accel = std::hypot(v.vx - old.vx, v.vy - old.vy) / 0.020;
    old = v;
    const auto* r = arena.data->xmat + 9 * base_;
    const double tilt = std::atan2(std::hypot(r[2], r[5]), r[8]) * 180 / 3.141592653589793;
    double gap = 0;
    for (int i : tires_) {
      // The flat playing surface is z=0. Use the collision spheres, not the visual tyres.
      const double bottom = arena.data->geom_xpos[3*i + 2] - arena.model->geom_size[3*i];
      gap = std::max(gap, 1000 * bottom);
    }
    max_gap_ = std::max(max_gap_, gap);
    max_tilt_ = std::max(max_tilt_, tilt);
    min_voltage_ = std::min(min_voltage_, drives.voltage);
    for (auto current : drives.current) peak_current_ = std::max(peak_current_, std::abs(current));
    peak_bus_ = std::max(peak_bus_, drives.bus_current);
    peak_speed_ = std::max(peak_speed_, speed);
    peak_accel_ = std::max(peak_accel_, accel);
    if (log_.is_open()) {
      const auto actual = arena.truth_pose();
      const double c = std::cos(actual.yaw), s = std::sin(actual.yaw);
      const auto record = [&](std::ostream& out, const auto& odometry) {
        const auto p = odometry.pose();
        const auto body = odometry.body_velocity();
        out << arena.data->time << ',' << stage << ',' << actual.x << ',' << actual.y
            << ',' << actual.yaw << ',' << p.x << ',' << p.y << ',' << p.yaw
            << ',' << c*v.vx + s*v.vy << ',' << -s*v.vx + c*v.vy << ',' << v.w
            << ',' << body.vx << ',' << body.vy << ',' << body.w
            << ',' << odometry.residual_mps() << '\n';
      };
      record(odometry_, arena.odometry());
      record(wheels_, arena.odometry().wheels());
      if (const auto& fusion = arena.odometry().fusion()) {
        const auto& scan = fusion->report();
        if (scan.sequence != last_scan_) {
          last_scan_ = scan.sequence;
          const auto& update = scan.update;
          scans_ << scan.start << ',' << scan.reference << ',' << scan.returns << ','
                 << update.inliers << ',' << update.iterations << ',' << update.rms << ','
                 << update.accepted << ',' << fusion->range_bias() << '\n';
        }
      }
      log_ << arena.data->time << ',' << stage << ',' << speed << ',' << accel;
      for (double current : drives.current) log_ << ',' << current;
      log_ << ',' << drives.bus_current << ',' << drives.voltage << ',' << tilt << ',' << gap << '\n';
    }
  }

  void goal(const Arena& arena, const std::string& name, double start, double duration,
            double x, double y, double micros) {
    const auto p = arena.truth_pose();
    const double now = arena.data->time;
    const double error = std::hypot(x-p.x,y-p.y)*1000;
    max_error_ = std::max(max_error_, error);
    std::cout << now << ' ' << name << " (" << x << ',' << y << ") err_mm=" << error << std::endl;
    if (goals_.is_open())
      goals_ << name << ',' << start << ',' << duration << ',' << now-start << ',' << x
             << ',' << y << ',' << p.x << ',' << p.y << ',' << p.yaw << ',' << error
             << ',' << micros << '\n';
  }
  double max_error_mm() const { return max_error_; }

  void report(std::ostream& stream) const {
    stream << " peak_mps=" << peak_speed_ << " peak_a20=" << peak_accel_
           << " peak_motor_A=" << peak_current_ << " peak_bus_A=" << peak_bus_
           << " min_bus_V=" << min_voltage_ << " peak_tilt_deg=" << max_tilt_
           << " max_tire_gap_mm=" << max_gap_;
  }

 private:
  int base_, steps_{};
  std::array<int, 4> tires_{};
  std::array<Velocity, 10> history_{};
  double max_gap_{}, max_tilt_{}, peak_speed_{}, peak_accel_{}, peak_current_{}, peak_bus_{};
  double min_voltage_ = std::numeric_limits<double>::infinity();
  unsigned last_scan_{};
  double max_error_{};
  std::ofstream log_, odometry_, wheels_, scans_, goals_;
};

}  // namespace haru27_sim
