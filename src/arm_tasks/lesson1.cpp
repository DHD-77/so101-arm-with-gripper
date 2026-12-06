#include <memory>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>

int main(int argc, char** argv){
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>(
        "lesson1",
        rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(True);
    )

    auto logger = node->get_logger();
    rclcpp::executers::SingleThreadedExecuter executer;
    executer.add_node(node);
    std::thread spinner([&executer]() { executer.spin(); });

    moveit::planning_interface::MoveGroupInterface arm(node, "ur10e_arm");

    arm.setStartStateToCurrentState();
    arm.setNamedTarget("hom");

    moveit::planning_interface::MoveGroupInterface::Plan plan;

    if (arm.plan(plan) == moveit::core::MoveitErrorCode::SUCCESS){
        arm.execute(plan);
    }
    else{
        RCLPP_ERROR(logger, "PLANNING FAILED!!!");
    }

    rclcpp.shutdown();
    spinner.join();

    return 0;




}











































