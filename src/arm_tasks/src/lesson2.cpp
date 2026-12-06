#include <chrono>
#include <memory>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <vector>

int main(int argc, char** argv){

    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>(
        "lesson2",
        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)
    );

    auto logger = node->get_logger();

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spinner([&executor]() { executor.spin(); });

    moveit::planning_interface::MoveGroupInterface arm(node, "ur10e_arm");
    arm.setMaxVelocityScalingFactor(0.8);                          // (2) NEW
    arm.setMaxAccelerationScalingFactor(0.8);

    // --- Part A: go home (lesson 1) ---
    arm.setStartStateToCurrentState();
    arm.setNamedTarget("home");
    moveit::planning_interface::MoveGroupInterface::Plan plan;
    if (arm.plan(plan) != moveit::core::MoveItErrorCode::SUCCESS) {
        RCLCPP_ERROR(logger, "Planning to home failed");
        rclcpp::shutdown();
        spinner.join();
        return 1;
    }
    arm.execute(plan);

    // --- Part B: where is the hand? ---
    rclcpp::sleep_for(std::chrono::seconds(1));                    // (3) NEW
    geometry_msgs::msg::Pose start = arm.getCurrentPose("tool0").pose;   // (4) NEW
    RCLCPP_INFO(logger, "planning frame: %s", arm.getPlanningFrame().c_str());
    RCLCPP_INFO(logger, "position:    x=%.3f y=%.3f z=%.3f",
                start.position.x, start.position.y, start.position.z);
    RCLCPP_INFO(logger, "orientation: x=%.3f y=%.3f z=%.3f w=%.3f",
                start.orientation.x, start.orientation.y,
                start.orientation.z, start.orientation.w);

    // --- Part C: straight line 10 cm down ---
    geometry_msgs::msg::Pose target = start;                       // (5) NEW
    target.position.z -= 0.9;

    
    std::vector<geometry_msgs::msg::Pose> waypoints;
    waypoints.push_back(target);

    moveit_msgs::msg::RobotTrajectory trajectory;
    double fraction = arm.computeCartesianPath(waypoints, 0.01, 0, trajectory);
     RCLCPP_INFO(logger, "Cartesian path: %.1f%% achieved", fraction * 100.0);

    if (fraction > 0.99) {                                         // (9) NEW
        arm.execute(trajectory);
    } 
    else {
    RCLCPP_ERROR(logger, "Straight line not fully possible, not moving");
    }

    RCLCPP_INFO(logger, "SUCCESS MY BOYYYY");
    rclcpp::shutdown();
    spinner.join();
    return 0;
}