#include "../src/object_perception.hpp"

#include <iostream>
#include <memory>
#include <string>

namespace {
void check(bool ok, const std::string& description) {
  if (!ok) throw std::runtime_error(description);
}

void test(mjModel& m) {
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(&m), mj_deleteData);
  auto& d = *data;
  auto body = [&](const char* name) {
    const int id = mj_name2id(&m, mjOBJ_BODY, name);
    check(id >= 0 && m.body_jntnum[id] == 1, name);
    return id;
  };
  auto position = [&](const char* name) {
    return d.qpos + m.jnt_qposadr[m.body_jntadr[body(name)]];
  };
  auto slide = [&](const char* name, double value) {
    const int joint = mj_name2id(&m, mjOBJ_JOINT, name);
    check(joint >= 0, name);
    d.qpos[m.jnt_qposadr[joint]] = value;
  };
  const haru27_sim::ObjectPerception camera(m);
  auto* robot = position("base_link");
  auto* ball = position("object_0100");
  const haru27_navigation::Pose start{robot[0],robot[1],0};
  auto observe = [&](int count) {
    mj_forward(&m, &d);
    auto balls = camera.balls(d, start);
    check(int(balls.size()) == count, "unexpected number of visible red balls");
    return balls;
  };
  const auto row = observe(9);
  for (int k = -4; k <= 4; ++k) {
    check(std::any_of(row.begin(), row.end(), [k](const auto& b) {
      return std::hypot(b.x+2.412, b.y-.15*k) < .002;
    }), "incorrect start-row centre");
  }
  ball[0] += .015;
  ball[1] -= .020;
  const auto shifted = observe(9);
  check(std::any_of(shifted.begin(), shifted.end(), [&](const auto& b) {
    return std::hypot(b.x-ball[0], b.y-ball[1]) < .002 && b.support >= 10;
  }), "independently displaced ball missed");

  // Keep geometry fixed and replace the colour alone. Then restore red and
  // put a blue ball closer to the lens on the same ray to test occlusion.
  const int red = m.body_geomadr[body("object_0100")];
  const int blue = m.body_geomadr[body("object_0203")];
  const int material = m.geom_matid[red];
  m.geom_matid[red] = m.geom_matid[blue];
  observe(8);
  m.geom_matid[red] = material;
  const auto* lens = d.cam_xpos + 3*mj_name2id(&m, mjOBJ_CAMERA, "rgbd");
  auto* blocker = position("object_0203");
  for (int i = 0; i < 3; ++i) blocker[i] = (ball[i]+lens[i])*.5;
  observe(8);

  mj_resetData(&m, &d);
  auto* front = position("front_4000");
  const double lane = front[1];
  front[0] += .027;
  front[1] -= .029;
  slide("reach", .230);
  slide("elevator", .240);
  slide("gripper_reach", .300);
  slide("ball_left", .0245);
  slide("ball_right", .0245);
  robot[1] = ball[1] = lane;
  ball[2] = .4314;
  for (double x : {-1.35, -1.20, -1.03}) {
    robot[0] = x;
    ball[0] = x+.530;
    mj_forward(&m, &d);
    const auto found = camera.front(d, {x,lane,0}, lane);
    check(found && std::hypot(found->x-front[0],found->y-front[1]) < .002,
          "loaded gripper obscured the displaced basket or biased its centre");
  }
  // Move the actual basket out of view while preserving the lane prior.
  front[1] += 1.;
  mj_forward(&m, &d);
  check(!camera.front(d, {robot[0],lane,0}, lane), "hallucinated absent basket");
}
}  // namespace

int main(int argc, char** argv) try {
  check(argc == 2, "expected a match XML path");
  char error[2048]{};
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
      mj_loadXML(argv[1], nullptr, error, sizeof(error)), mj_deleteModel);
  check(bool(model), error);
  test(*model);
  std::cout << "RGB-D ball, rim, colour and occlusion checks passed\n";
} catch (const std::exception& e) {
  std::cerr << e.what() << '\n';
  return 1;
}
