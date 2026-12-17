#include "../src/referee.hpp"

#include <array>
#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>

namespace {

constexpr std::array<const char *, 4> fronts{"front_6000", "front_4000", "front_2000", "front_0"};

void check(bool ok, const std::string &message) {
  if (!ok) throw std::runtime_error(message);
}

struct Trial {
  const mjModel *m;
  std::unique_ptr<mjData, decltype(&mj_deleteData)> d;
  haru27_sim::Referee judge;

  explicit Trial(const mjModel *model) : m(model), d(mj_makeData(m), mj_deleteData), judge(m) {}

  int id(mjtObj type, const char *name) const {
    const int result = mj_name2id(m, type, name);
    check(result >= 0, std::string("Missing model element: ") + name);
    return result;
  }

  double lane(int i) const { return m->body_pos[3 * id(mjOBJ_BODY, fronts[i]) + 1]; }

  mjtNum *place(const char *name, double x, double y, double z) {
    const int joint = m->body_jntadr[id(mjOBJ_BODY, name)];
    auto *p = d->qpos + m->jnt_qposadr[joint];
    p[0] = x;
    p[1] = y;
    p[2] = z;
    mju_zero(d->qvel + m->jnt_dofadr[joint], 6);
    return p;
  }

  void slide(const char *name, double position) {
    d->qpos[m->jnt_qposadr[id(mjOBJ_JOINT, name)]] = position;
  }

  double height(const char *name) const { return d->xpos[3 * id(mjOBJ_BODY, name) + 2]; }

  void command(const char *name, double value) {
    d->ctrl[id(mjOBJ_ACTUATOR, name)] = value;
  }

  bool contact(const char *one, const char *two) const {
    const int a = id(mjOBJ_BODY, one), b = id(mjOBJ_BODY, two);
    for (int i = 0; i < d->ncon; ++i) {
      const auto &c = d->contact[i];
      if (c.exclude || c.geom[0] < 0 || c.geom[1] < 0) continue;
      const int u = m->body_rootid[m->geom_bodyid[c.geom[0]]];
      const int v = m->body_rootid[m->geom_bodyid[c.geom[1]]];
      if ((u == a && v == b) || (u == b && v == a)) return true;
    }
    return false;
  }

  void simulate(double seconds) {
    for (int i = 0; i < std::lround(seconds / m->opt.timestep); ++i) {
      mj_step(m, d.get());
      judge.observe(d.get());
    }
  }

  // Check both valve states in mid-transition, then finish the normal dwell.
  void actuate(const char *left, const char *right, bool close, double seconds) {
    command(left, close);
    command(right, close);
    simulate(0.026);
    for (const char *name : {left, right}) {
      const int adr = m->actuator_actadr[id(mjOBJ_ACTUATOR, name)];
      check(adr >= 0, std::string("Missing valve filter: ") + name);
      const double fraction = close ? d->act[adr] : 1 - d->act[adr];
      check(fraction > 0.5 && fraction < 0.8, std::string("Unexpected valve response: ") + name);
    }
    simulate(seconds - 0.026);
  }

  // Fixed-pose fixtures isolate referee transitions from motion planning. Let
  // MuJoCo generate the contact manifold, then hold it past the debounce time.
  void sample_pose() {
    mj_forward(m, d.get());
    for (int i = 0; i < 5; ++i) {
      judge.observe(d.get());
      d->time += m->opt.timestep;
    }
  }

  void hold_front(int i, double x) {
    slide("gripper_reach", 0.300);
    slide("gripper_lift", 0.035);
    slide("gripper_left", 0.049);
    slide("gripper_right", 0.049);
    place("base_link", x - 0.530, lane(i), 0.160);
    place(fronts[i], x, lane(i), 0.032);
    sample_pose();
  }

  void expect_violation(const std::string &rule) const {
    check(judge.violation().find(rule) == 0, "Expected " + rule + ", got " + judge.violation());
  }
};

void test_drops(const mjModel *model) {
  Trial t(model);
  t.simulate(0.5);
  check(t.judge.violation().empty() && t.judge.camp_count() == 0 && t.judge.lifts() == 0,
        "Resting field triggered a ruling");
  t.place("object_0080", -1.713, 0, 0.50);
  t.simulate(0.8);
  check(t.judge.camp_count() == 1 && t.judge.violation().empty(),
        "Normal camp drop did not count exactly once: " + t.judge.violation());
  t.place("object_0080", -1.95, 0, 0.50);
  t.simulate(0.02);
  t.expect_violation("2.6/2.7");

  Trial early(model);
  early.place("object_0080", 0, early.lane(0), 0.50);
  early.simulate(0.8);
  early.expect_violation("2.7.8");
}

void test_illegal_handling(const mjModel *model) {
  Trial drag(model);
  drag.simulate(0.02);
  drag.place(fronts[0], 0.006, drag.lane(0), 0);
  drag.simulate(0.02);
  drag.expect_violation("2.7.9");
  drag.place(fronts[0], 0, drag.lane(1), 0);
  drag.sample_pose();
  drag.expect_violation("2.7.9");  // Preserve the first reason.

  Trial tip(model);
  auto *p = tip.place(fronts[0], 0, tip.lane(0), 0.145);
  p[3] = p[5] = std::sqrt(0.5);  // 90 degrees about Y, rim against the floor.
  tip.sample_pose();
  tip.expect_violation("2.7.10");

  Trial unpaid(model);
  unpaid.hold_front(0, 0);
  unpaid.expect_violation("2.7.2");

  Trial pair(model);
  // Close the fingers around the first ball. The second rests against its
  // upper front quadrant, clear of the fingers and the overhead stop.
  pair.slide("ball_left", 0.025);
  pair.slide("ball_right", 0.025);
  pair.place("object_0080", -2.812, 0, 0.1925);
  pair.place("object_0082", -2.752, 0, 0.2165);
  pair.sample_pose();
  check(pair.contact("base_link", "object_0080") && pair.contact("object_0080", "object_0082") &&
        !pair.contact("base_link", "object_0082"), "Expected indirect support of the second ball");
  pair.expect_violation("2.5.2");
}

void test_pneumatics(const mjModel *model) {
  Trial ball(model);
  // Begin over the central plant. Only actuator commands move the mechanism
  // after setup. Return the ball to the floor without going to the camp.
  ball.place("base_link", -3.012, 0, 0.160);
  ball.slide("reach", 0.300);
  ball.command("reach_cmd", 0.300);
  ball.slide("elevator", -0.158);
  ball.command("elevator_cmd", -0.158);
  ball.simulate(0.15);
  ball.actuate("ball_left_cmd", "ball_right_cmd", true, 0.20);
  const int steps = static_cast<int>(std::lround(0.50 / model->opt.timestep));
  for (int i = 1; i <= steps; ++i) {
    const double u = static_cast<double>(i) / steps;
    ball.command("elevator_cmd", -0.158 + 0.398 * u * u * (3 - 2 * u));
    ball.simulate(model->opt.timestep);
  }
  ball.simulate(0.11);
  check(ball.height("object_0100") > 0.40 && ball.contact("base_link", "object_0100"),
        "Ball did not follow the pneumatic fingers");
  ball.actuate("ball_left_cmd", "ball_right_cmd", false, 0.60);
  check(ball.height("object_0100") < 0.05 && !ball.contact("base_link", "object_0100") &&
        ball.judge.camp_count() == 0 && ball.judge.violation().empty(),
        "Failed to release the ball onto the floor: " + ball.judge.violation());

  Trial front(model);
  front.place("object_0080", -1.713, 0, 0.043);
  front.place("base_link", -0.530, front.lane(1), 0.160);
  front.slide("gripper_reach", 0.300);
  front.command("gripper_reach_cmd", 0.300);
  front.simulate(0.20);
  front.actuate("gripper_left_cmd", "gripper_right_cmd", true, 0.35);
  front.command("gripper_lift_cmd", 0.035);
  front.simulate(0.35);
  check(front.height(fronts[1]) > 0.020 && !front.judge.grounded(1) && front.judge.lifts() == 1,
        "Pneumatic basket lift did not consume one credit");
  front.command("gripper_lift_cmd", 0);
  front.simulate(0.35);
  check(front.judge.grounded(1), "Basket must land before release");
  front.actuate("gripper_left_cmd", "gripper_right_cmd", false, 0.40);
  check(!front.contact("base_link", fronts[1]) && front.judge.lifts() == 1 &&
        front.judge.violation().empty(), "Basket release failed: " + front.judge.violation());
}

void test_possession(const mjModel *model) {
  Trial t(model);
  const char *bank[] = {"object_0080", "object_0082", "object_0084", "object_0086"};
  const char *load[] = {"object_0088", "object_0090", "object_0092", "object_0094"};
  for (int i = 0; i < 4; ++i) {
    t.place(bank[i], -1.713 + (i % 2 ? 0.04 : -0.04), i > 1 ? 0.04 : -0.04, 0.043);
  }
  t.sample_pose();
  check(t.judge.camp_count() == 4, "Four separate camp deposits expected");
  for (int i = 0; i < 4; ++i) {
    t.hold_front(i, 0);
    t.hold_front(i, 1.310);
    check(!t.judge.inside(i), "Rim overlaps white line");
    t.hold_front(i, 1.338);
    check(t.judge.inside(i) && !t.judge.grounded(i) && t.judge.lifts() == i + 1,
          "One continuous lift should consume one credit");
    t.place(load[i], 1.338, t.lane(i), 0.075);
    t.sample_pose();
    check(t.judge.stored(i) && t.judge.completed() == i, "Held front scored before release");
    t.place(fronts[i], 1.338, t.lane(i), 0);
    t.place(load[i], 1.338, t.lane(i), 0.043);
    t.slide("gripper_lift", 0);
    t.slide("gripper_left", 0);
    t.slide("gripper_right", 0);
    t.sample_pose();
    check(t.judge.completed() == i + 1 && !t.judge.possession(), "Jaws still in opponent head");
    t.place("base_link", -0.95, t.lane(i), 0.16);
    t.sample_pose();
    check(!t.judge.possession(), "Rear of robot still in own head");
    t.place("base_link", 0.15, t.lane(i), 0.16);
    t.sample_pose();
  }
  check(t.judge.possession() && t.judge.violation().empty(),
        "Expected possession after final withdrawal: " + t.judge.violation());
  // The raised ball gripper's guide reaches x=1.092 m. This overlaps
  // the upstream tape at 1.081 m, but clears the drawing edge at 1.138 m.
  const bool upstream = mj_name2id(model, mjOBJ_GEOM, "mark_0362") >= 0;
  t.slide("gripper_reach", 0);
  t.slide("elevator", 0.240);
  t.slide("reach", 0.230);
  t.place("base_link", 0.540, t.lane(3), 0.16);
  t.sample_pose();
  check(t.judge.possession() == !upstream, "Incorrect head boundary for the raised ball gripper");
  t.slide("reach", 0.300);
  t.sample_pose();
  check(!t.judge.possession(), "Extended ball gripper still overlaps head tape");
  t.slide("reach", 0);
  t.sample_pose();
  check(t.judge.possession(), "Retracted ball gripper must clear head tape");
}

}  // namespace

int main(int argc, char **argv) {
  try {
    check(argc == 2, "Usage: test_referee MATCH.xml");
    char error[1024]{};
    std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(
        mj_loadXML(argv[1], nullptr, error, sizeof(error)), mj_deleteModel);
    check(model != nullptr, error);
    test_drops(model.get());
    test_illegal_handling(model.get());
    test_pneumatics(model.get());
    test_possession(model.get());
    std::cout << "Referee tests passed\n";
    return 0;
  } catch (const std::exception &e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
