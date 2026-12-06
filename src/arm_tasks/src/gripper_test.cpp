#include <memory>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>

using moveit::planning_interface::MoveGroupInterface;

// Plan to a named state of one group, and execute only if planning worked.
static bool go_named(MoveGroupInterface& group, const std::string& name,
                     rclcpp::Logger logger)
{
  group.setStartStateToCurrentState();
  group.setNamedTarget(name);
  MoveGroupInterface::Plan plan;
  if (group.plan(plan) != moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_ERROR(logger, "Planning to '%s' failed", name.c_str());
    return false;
  }
  auto result = group.execute(plan);
  if (result != moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_ERROR(logger, "Executing '%s' failed", name.c_str());
    return false;
  }
  RCLCPP_INFO(logger, "Reached '%s'", name.c_str());
  return true;
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
      "gripper_test",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  auto logger = node->get_logger();

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() { executor.spin(); });

  MoveGroupInterface gripper(node, "gripper");

  bool ok = go_named(gripper, "close", logger);
  if (ok) {
    rclcpp::sleep_for(std::chrono::seconds(1));
    go_named(gripper, "open", logger);
  }

  rclcpp::shutdown();
  spinner.join();
  return ok ? 0 : 1;
}