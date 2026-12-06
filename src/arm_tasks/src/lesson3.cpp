#include <memory>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <chrono>
#include <string>
#include <vector>

using moveit::planning_interface::MoveGroupInterface;
using moveit::core::MoveItErrorCode;

static const rclcpp::Logger LOG = rclcpp::get_logger("lesson3");

static bool go_named(MoveGroupInterface& g, const std::string& name){
    g.setStartStateToCurrentState();

    if(!g.setNamedTarget(name)){
        RCLCPP_ERROR(LOG, "no position named %s.", name.c_str());
        return false;
    }

    MoveGroupInterface::Plan plan;

    g.plan(plan);

    if (g.plan(plan) != MoveItErrorCode::SUCCESS){
        RCLCPP_ERROR(LOG, "planning to %s failed", name.c_str());
        return false;
    }

    return g.execute(plan) == MoveItErrorCode::SUCCESS;
}


static bool go_line(MoveGroupInterface& g, const geometry_msgs::msg::Pose target){
    g.setStartStateToCurrentState();
    std::vector<geometry_msgs::msg::Pose> waypoints{target};
    moveit_msgs::msg::RobotTrajectory trajectory;
    double fraction = g.computeCartesianPath(waypoints, 0.01, 0.0, trajectory);
    if (fraction < 0.99){
        RCLCPP_ERROR(LOG, "Fraction is %f, not possible to plan", fraction * 100);
        return false;
    }
    return g.execute(trajectory) == MoveItErrorCode::SUCCESS;
}


static bool step(const char* what, bool ok){
    if (ok) RCLCPP_INFO(LOG, "OK:     %s", what);
    else    RCLCPP_ERROR(LOG, "FAILED: %s  -> stopping", what);
    return ok;
}


int main(int argc, char** argv){

    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>(
    "lesson3",
    rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spinner([&executor]() { executor.spin(); });

    MoveGroupInterface arm(node, "ur10e_arm");
    arm.setMaxVelocityScalingFactor(0.2);
    arm.setMaxAccelerationScalingFactor(0.2);

    bool ok = true;
    ok = ok && step("go home", go_named(arm, "home"));
    geometry_msgs::msg::Pose start;
    geometry_msgs::msg::Pose down;

    if (ok){
        rclcpp::sleep_for(std::chrono::seconds(1));
        start = arm.getCurrentPose("tool0").pose;
        down = start;
        down.position.z -= 0.1;
    }

    ok = ok && step("down", go_line(arm, down));
    ok = ok && step("10 cm up",   go_line(arm, start));
    ok = ok && step("go home",    go_named(arm, "home"));

    RCLCPP_INFO(LOG, ok ? "lesson 3 finished" : "lesson 3 aborted");

    rclcpp::shutdown();
    spinner.join();
    return ok ? 0 : 1;


    }