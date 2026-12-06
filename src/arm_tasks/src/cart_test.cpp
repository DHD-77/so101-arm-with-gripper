#include <memory>
#include <thread>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
      "cart_test",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  auto logger = node->get_logger();

  // MoveGroupInterface waits for callbacks, so spin the node in another thread
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() { executor.spin(); });

  moveit::planning_interface::MoveGroupInterface arm(node, "ur10e_arm");
  arm.setMaxVelocityScalingFactor(0.2);
  arm.setMaxAccelerationScalingFactor(0.2);

  // 1) Joint-space move to the named pose from the SRDF
  arm.setStartStateToCurrentState();
  arm.setNamedTarget("home");
  moveit::planning_interface::MoveGroupInterface::Plan plan;
  if (arm.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS) {
    arm.execute(plan);
  } else {
    RCLCPP_ERROR(logger, "Planning to home failed");
    rclcpp::shutdown(); spinner.join(); return 1;
  }

  // 2) Where is the hand now? (forward kinematics)
  geometry_msgs::msg::Pose start = arm.getCurrentPose("tool0").pose;
  RCLCPP_INFO(logger, "tool0 at x=%.3f y=%.3f z=%.3f",
              start.position.x, start.position.y, start.position.z);

  // 3) Straight line 10 cm down, same orientation
  std::vector<geometry_msgs::msg::Pose> waypoints;
  geometry_msgs::msg::Pose target = start;
  target.position.z -= 0.10;
  waypoints.push_back(target);

  moveit_msgs::msg::RobotTrajectory trajectory;
  double fraction = arm.computeCartesianPath(waypoints, 0.01, 0.0, trajectory);
  RCLCPP_INFO(logger, "Cartesian path: %.1f%% achieved", fraction * 100.0);

  if (fraction > 0.99) {
    arm.execute(trajectory);
  } else {
    RCLCPP_ERROR(logger, "Straight line not fully possible, not executing");
  }

  rclcpp::shutdown();
  spinner.join();
  return 0;
}