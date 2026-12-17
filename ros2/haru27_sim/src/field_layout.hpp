#pragma once

#include <mujoco/mujoco.h>

namespace haru27_sim {

// Surveyed map spacing. Never derive this from a movable basket.
inline double lane_center(const mjModel* model, int index) {
  const int id = mj_name2id(model, mjOBJ_NUMERIC, "lane_step");
  const double step = id < 0 ? 1. : model->numeric_data[model->numeric_adr[id]];
  return step * (3. - 2.*index);
}

}  // namespace haru27_sim
