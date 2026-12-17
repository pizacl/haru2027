#include "../src/match_audit.hpp"

#include <algorithm>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using haru27_sim::MatchAudit;

void check(bool condition, const std::string& message) {
  if (!condition) throw std::runtime_error(message);
}

void expect_rejected(const MatchAudit& audit, const std::string& reason) {
  try {
    audit.finish();
  } catch (const std::runtime_error& error) {
    check(std::string(error.what()).find(reason) == 0, error.what());
    return;
  }
  throw std::runtime_error("Unexpected possession");
}

std::vector<std::string> lines(const std::string& path) {
  std::ifstream file(path);
  check(file.good(), "Missing " + path);
  std::vector<std::string> result;
  for (std::string row; std::getline(file, row);) result.push_back(row);
  return result;
}

void exercise(const mjModel* model, mjData* data, const std::string& directory) {
  const auto position = [&](const char* name) {
    int id = mj_name2id(model, mjOBJ_BODY, name);
    check(id >= 0, name);
    return data->qpos + model->jnt_qposadr[model->body_jntadr[id]];
  };
  mj_forward(model, data);
  MatchAudit audit(model, data, directory);
  std::vector<mjtNum> before(mj_stateSize(model, mjSTATE_INTEGRATION)), after(before.size());
  for (int step = 1; step <= 41; ++step) {
    // A dragged basket invalidates the run. A later camp deposit must still
    // be observed and logged, without affecting the simulated robot.
    if (step == 10) position("front_6000")[0] += .010;
    if (step == 22) {
      auto* ball = position("object_0080");
      ball[0] = -1.713;
      ball[1] = 0;
      ball[2] = .043;
    }
    mj_step(model, data);
    mj_getState(model, data, before.data(), mjSTATE_INTEGRATION);
    const std::string stage = step < 22 ? "early" : "continued";
    audit.update(data, stage);
    if (step == 27) audit.scan_frame(data, stage);
    mj_getState(model, data, after.data(), mjSTATE_INTEGRATION);
    check(before == after, "Audit changed the simulation");
  }
  expect_rejected(audit, "2.7.9");
  const auto events = lines(directory + "/events.csv");
  check(events.size() == 2 && events[1] == "0.048,continued,1,0,0,0",
        "Missing post-violation camp event");
  const auto frames = lines(directory + "/frames.csv");
  check(frames.size() == 4 && frames[1].find("0.002,early,") == 0 &&
        frames[2].find("0.042,early,") == 0 && frames[3].find("0.082,continued,1,0,0,") == 0,
        "Replay no longer follows the 25 Hz schedule");
  const auto scans = lines(directory + "/scan_frames.csv");
  check(scans.size() == 2 && scans[0] == frames[0] &&
        scans[1].find("0.054,continued,1,0,0,") == 0 &&
        std::count(scans[1].begin(), scans[1].end(), ',') == model->nq + 4,
        "Sweep frame is missing the synchronized pose or counters");

  mj_resetData(model, data);
  mj_forward(model, data);
  MatchAudit unfinished(model, data, "");
  mj_step(model, data);
  unfinished.update(data, "idle");
  expect_rejected(unfinished, "no possession");
  position("base_link")[0] += .4;
  mj_forward(model, data);
  MatchAudit invalid_start(model, data, "");
  expect_rejected(invalid_start, "robot outside start envelope");
}
}  // namespace

int main(int argc, char** argv) {
  try {
    check(argc == 3, "Usage: test_match_audit MATCH_XML OUTPUT_DIRECTORY");
    char error[1024]{};
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
        mj_loadXML(argv[1], nullptr, error, sizeof(error)), mj_deleteModel);
    check(model != nullptr, error);
    std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model.get()), mj_deleteData);
    check(data != nullptr, "mj_makeData failed");
    exercise(model.get(), data.get(), argv[2]);
    std::cout << "Match audit tests passed\n";
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
