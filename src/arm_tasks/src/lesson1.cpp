#include <memory>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <chrono>

int main(int argc, char** argv){
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>(
        "lesson1",
        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)
    );

    auto logger = node->get_logger();
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spinner([&executor]() { executor.spin(); });

    moveit::planning_interface::MoveGroupInterface arm(node, "ur10e_arm");

    arm.setStartStateToCurrentState();
   

    if (!arm.setNamedTarget("home")) {
    RCLCPP_ERROR(logger, "Named target 'home' does not exist");
    rclcpp::shutdown();
    spinner.join();
    return 1;
}
    moveit::planning_interface::MoveGroupInterface::Plan plan;

    if (arm.plan(plan) == moveit::core::MoveItErrorCode::SUCCESS){
        arm.execute(plan);
    }
    else{
        RCLCPP_ERROR(logger, "PLANNING FAILED!!!");
    }
    rclcpp::shutdown();
    spinner.join();

    return 0;




}