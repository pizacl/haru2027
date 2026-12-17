#include <behaviortree_cpp/bt_factory.h>

#include <stdexcept>
#include <string>
#include <vector>

namespace {

using Status = BT::NodeStatus;
using Trace = std::vector<std::string>;

// Only test doubles are registered here. The installed XML requires real
// implementations of the conditions and actions from its caller.
class DelayedCarry : public BT::StatefulActionNode {
 public:
  using StatefulActionNode::StatefulActionNode;
  static BT::PortsList providedPorts() { return {}; }
  Status onStart() override { return Status::RUNNING; }
  Status onRunning() override { return Status::SUCCESS; }
  void onHalted() override {}
};

void check(bool condition, const std::string& message) {
  if (!condition) {
    throw std::runtime_error(message);
  }
}

void exercise(const char* xml, const std::string& failed_condition) {
  bool credit = failed_condition != "HasLiftCredit";
  bool in_transit = false;
  Trace trace;
  BT::BehaviorTreeFactory factory;
  factory.registerNodeType<DelayedCarry>("CarryToOpponentHead");
  factory.registerSimpleCondition("HasLiftCredit", [&](BT::TreeNode&) {
    trace.emplace_back("HasLiftCredit");
    return credit ? Status::SUCCESS : Status::FAILURE;
  });
  for (const std::string id : {"TrenchAvailable", "HoldingOwnSupply", "ChassisStopped",
                               "FrontFullyInsideOpponentHead", "SupplyStored", "FrontGrounded"}) {
    factory.registerSimpleCondition(id, [&, id](BT::TreeNode&) {
      trace.push_back(id);
      // Simulate losing the ball during transport, after the initial check.
      const bool fail = id == failed_condition && (id != "HoldingOwnSupply" || in_transit);
      return fail ? Status::FAILURE : Status::SUCCESS;
    });
  }
  for (const std::string id : {"GraspFront", "LiftFront", "DropSupplyByGravity",
                               "LowerFront", "ReleaseFront", "RetreatFromHead"}) {
    factory.registerSimpleAction(id, [&, id](BT::TreeNode&) {
      trace.push_back(id);
      if (id == "LiftFront") {
        credit = false;
      }
      return Status::SUCCESS;
    });
  }
  auto tree = factory.createTreeFromFile(xml);
  const auto first = tree.tickOnce();
  if (failed_condition == "HasLiftCredit" || failed_condition == "TrenchAvailable") {
    Trace blocked{"HasLiftCredit"};
    if (failed_condition == "TrenchAvailable") {
      blocked.emplace_back("TrenchAvailable");
    }
    check(first == Status::FAILURE && trace == blocked,
          "pickup must stop at " + failed_condition);
    return;
  }

  Trace expected{"HasLiftCredit", "TrenchAvailable", "HoldingOwnSupply", "GraspFront", "LiftFront"};
  check(first == Status::RUNNING && !credit && trace == expected,
        "transport must be pending with the lift credit spent");
  in_transit = true;
  const auto second = tree.tickOnce();
  for (const std::string id : {"FrontFullyInsideOpponentHead", "ChassisStopped",
                               "HoldingOwnSupply", "DropSupplyByGravity", "SupplyStored",
                               "LowerFront", "FrontGrounded", "ReleaseFront", "RetreatFromHead"}) {
    expected.push_back(id);
    if (id == failed_condition) {
      break;
    }
  }
  check(second == (failed_condition.empty() ? Status::SUCCESS : Status::FAILURE),
        "unexpected delivery status for " + failed_condition);
  check(trace == expected, "actions out of order or continued past " + failed_condition);
}

}  // namespace

int main(int argc, char** argv) {
  check(argc == 2, "expected path to deliver_front.xml");
  for (const char* failure : {"", "HasLiftCredit", "TrenchAvailable", "FrontFullyInsideOpponentHead",
                              "ChassisStopped", "HoldingOwnSupply", "SupplyStored", "FrontGrounded"}) {
    exercise(argv[1], failure);
  }
}
