#pragma once

#include "referee.hpp"

#include <array>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>

namespace haru27_sim {

// One-way observer. Read the contact manifold after each mj_step, before it
// is overwritten. No score, violation or true pose goes back to the driver.
class MatchAudit {
 public:
  MatchAudit(const mjModel* model, const mjData* initial, const std::string& directory)
      : judge_(model), nq_(model->nq), directory_(directory) {
    const int base = mj_name2id(model, mjOBJ_BODY, "base_link");
    if (model->body_subtreemass[base] > 20.0) failure_ = "robot exceeds mass limit";
    if (failure_.empty() && !judge_.fits_robot(initial, true))
      failure_ = "robot outside start envelope";

    if (directory_.empty()) return;
    std::filesystem::create_directories(directory_);
    events_.open(directory_ / "events.csv");
    if (!events_) throw std::runtime_error("cannot create events.csv");
    events_ << "time_s,stage,camp,lifts,completed,possession\n";
    open_frames(frames_, "frames.csv");
  }

  void update(const mjData* data, const std::string& stage) {
    judge_.observe(data);
    if (failure_.empty()) {
      if (!judge_.fits_robot(data, false)) failure_ = "robot exceeds 1 m envelope";
      else if (!judge_.violation().empty()) failure_ = judge_.violation();
      else if (data->time > 180.0) failure_ = "180 s timeout";
      if (!failure_.empty())
        failure_ += " at t=" + std::to_string(data->time) + " stage=" + stage;
    }
    const bool valid = failure_.empty() && judge_.possession();
    if (valid && first_win_ == 0) first_win_ = data->time;
    const std::array<int, 4> current{
        judge_.camp_count(), judge_.lifts(), judge_.completed(), int(valid)};
    if (events_.is_open() && counts_ != current) {
      events_ << data->time << ',' << stage;
      for (int value : current) events_ << ',' << value;
      events_ << '\n';
    }
    counts_ = current;
    if (frames_.is_open() && steps_++ % 20 == 0) write_frame(frames_, data, stage);
  }

  // Called after update on the same step that a full LiDAR sweep becomes
  // available. The sensor pipeline owns that timing, independently of scoring.
  void scan_frame(const mjData* data, const std::string& stage) {
    if (directory_.empty()) return;
    if (!scan_frames_.is_open()) {
      open_frames(scan_frames_, "scan_frames.csv");
      scan_frames_ << std::setprecision(12);
    }
    write_frame(scan_frames_, data, stage);
  }

  void finish() const {
    for (auto* log : {&events_, &frames_, &scan_frames_}) {
      if (log->is_open() && !log->flush()) throw std::runtime_error("cannot flush audit log");
    }
    if (!failure_.empty()) throw std::runtime_error(failure_);
    if (!judge_.possession() || first_win_ <= 0)
      throw std::runtime_error("no possession after retreat");
    std::cout << std::fixed << std::setprecision(4) << "POSSESSION time_s=" << first_win_
              << " camp=" << judge_.camp_count() << " lifts=" << judge_.lifts()
              << " fronts=" << judge_.completed();
  }

 private:
  Referee judge_;
  int nq_;
  std::filesystem::path directory_;
  mutable std::ofstream events_, frames_, scan_frames_;
  std::string failure_;
  std::array<int, 4> counts_{};
  double first_win_ = 0;
  unsigned steps_ = 0;

  void open_frames(std::ofstream& log, const char* name) const {
    log.open(directory_ / name);
    if (!log) throw std::runtime_error(std::string("cannot create ") + name);
    log << "time_s,stage,camp,lifts,completed";
    for (int i = 0; i < nq_; ++i) log << ",q" << i;
    log << '\n';
  }

  void write_frame(std::ostream& log, const mjData* data, const std::string& stage) const {
    log << data->time << ',' << stage << ',' << counts_[0] << ',' << counts_[1] << ',' << counts_[2];
    for (int i = 0; i < nq_; ++i) log << ',' << data->qpos[i];
    log << '\n';
  }
};

}  // namespace haru27_sim
