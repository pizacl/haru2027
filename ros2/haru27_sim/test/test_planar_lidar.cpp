#include "../src/planar_lidar.hpp"

#include <iostream>
#include <memory>
#include <string>

namespace {
void check(bool ok, const std::string& what) {
  if (!ok) throw std::runtime_error(what);
}

void test(const mjModel& m) {
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(&m), mj_deleteData);
  auto& d = *data;
  const haru27_sim::PlanarLidar lidar(m);
  const int base = mj_name2id(&m, mjOBJ_BODY, "base_link");
  auto place = [&](const char* name, double x, double y, double z) {
    const int b = mj_name2id(&m, mjOBJ_BODY, name);
    check(b >= 0 && m.body_jntnum[b] == 1, name);
    double* p = d.qpos + m.jnt_qposadr[m.body_jntadr[b]];
    p[0] = x;
    p[1] = y;
    p[2] = z;
    return p;
  };
  std::array<double, 1081> ranges;
  mj_forward(&m, &d);
  lidar.sample(d, 0, 1081, ranges.data());
  check(std::isinf(ranges[540]), "start wall must occlude inside the 100 mm blind zone");

  // Cross-check against MuJoCo's full-scene ray tracer. Test the exposed
  // segment map separately, only on actual returns from the fixed walls.
  int self = 0, moving = 0, walls = 0;
  for (const auto& xy : {std::array<double, 2>{-3.012, 0}, {-2.303, 0}, {-.53, 1},
                         {.808, 1}, {-1.8, -2.9}}) {
    place("base_link", xy[0], xy[1], .16);
    mj_forward(&m, &d);
    lidar.sample(d, 0, 1081, ranges.data());
    const double p[] = {xy[0]+lidar.x(), xy[1]+lidar.y(), .072};
    for (int i = 0; i < 1081; ++i) {
      const double v[] = {std::cos(lidar.angle(i)), std::sin(lidar.angle(i)), 0};
      int g = -1;
      const double r = mj_ray(&m, &d, p, v, nullptr, 1, -1, &g, nullptr);
      check(g >= 0, "ray escaped the closed field");
      const int owner = m.body_rootid[m.geom_bodyid[g]];
      if (owner == base) {
        ++self;
        check(std::isinf(ranges[i]), "own tyre did not mask the wall");
        continue;
      }
      check(std::abs(ranges[i]-r) < 1e-7, "first return differs from mj_ray");
      if (owner != 0) {
        ++moving;
        continue;
      }
      ++walls;
      const double x = p[0]+r*v[0], y = p[1]+r*v[1];
      const auto on_wall = [&](const auto& s) {
        return std::hypot(x-std::clamp(x, s.x1, s.x2), y-std::clamp(y, s.y1, s.y2)) < 1e-7;
      };
      check(std::any_of(lidar.walls().begin(), lidar.walls().end(), on_wall),
            "visible timber surface missing from the independent map");
    }
  }
  check(self && moving && walls, "expected tyre, basket and wall intersections");

  // A 65 mm ball on the floor lies below the scan. Raise it into the beam:
  // it must now replace the wall and disappear again when moved too close.
  auto* robot = place("base_link", -2.1, .75, .16);
  const double sensor_x = robot[0] + lidar.x();
  auto center = [&](double distance, double z) {
    place("object_0100", sensor_x-distance, .75, z);
    mj_forward(&m, &d);
    ranges.fill(-1);
    lidar.sample(d, 540, 541, ranges.data());
    check(ranges[539] == -1 && ranges[541] == -1, "partial scan wrote beyond its interval");
    return ranges[540];
  };
  check(std::abs(center(.5, .0325) - (sensor_x+3.462)) < 1e-8, "floor ball blocked ray");
  check(std::abs(center(.5, .072) - .4675) < 1e-8, "missed first intersection on raised ball");
  check(std::isinf(center(.11, .072)), "blind-zone ball allowed a wall return");

  // As after mj_step, xpos/xquat refer to the previous pose and qpos to
  // the next pose. Check translation and the rotating sensor lever arm.
  mj_resetData(&m, &d);
  robot = place("base_link", -3.012, 0, .16);
  mj_forward(&m, &d);
  robot[0] += .006;
  robot[3] = std::cos(.003);
  robot[6] = std::sin(.003);
  const double dt = .025/1440.;
  lidar.sample(d, 510, 575, ranges.data(), .0003, dt);
  for (int i = 510; i < 575; ++i) {
    const double u = (.0003 + (i-510)*dt) / m.opt.timestep;
    const double yaw = .006*u;
    const double origin = -3.012 + .006*u + lidar.x()*std::cos(yaw);
    const double expected = (-3.462-origin)/std::cos(lidar.angle(i)+yaw);
    check(std::abs(ranges[i]-expected) < 1e-8, "incorrect per-ray acquisition pose");
  }
  std::cout << "segments=" << lidar.walls().size() << " walls=" << walls
            << " self=" << self << " moving=" << moving << '\n';
}
}  // namespace

int main(int argc, char** argv) {
  try {
    check(argc == 2, "usage: test_planar_lidar match.xml");
    char error[2048]{};
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> m(
        mj_loadXML(argv[1], nullptr, error, sizeof(error)), mj_deleteModel);
    check(m != nullptr, error);
    test(*m);
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
