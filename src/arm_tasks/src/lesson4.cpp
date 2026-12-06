#include <memory>
#include <thread>
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <chrono>
#include <string>



using moveit::planning_interface::MoveGroupInterface;
using moveit::core::MoveItErrorCode;


static const rclcpp::Logger LOG = rclcpp::get_logger("lesson4");

static bool go_named(MoveGroupInterface &g, const std::string& name){
    g.setStartStateToCurrentState();

    if(!g.setNamedTarget(name)){
        RCLCPP_ERROR(LOG, "NO NAMED TARGET %s", name.c_str());
        return false;
    }

    MoveGroupInterface::Plan plan;

    if(g.plan(plan) != MoveItErrorCode::SUCCESS){
        RCLCPP_ERROR(LOG, "PLANNING FALIED TO %s", name.c_str());
        return false;
    }


    return g.execute(plan) == MoveItErrorCode::SUCCESS;

}



static bool step(const char* what, bool ok){
    if (ok){
        RCLCPP_INFO(LOG, "OK: %s", what);
    }
    else{
        RCLCPP_ERROR(LOG, "FAILED: %s", what);
    }

    return ok;
}




static bool check_position(MoveGroupInterface& g, double expected, double tolerance){

    rclcpp::sleep_for(std::chrono::seconds(1));
    std::vector<double> q = g.getCurrentJointValues();

    if(q.empty()){
        RCLCPP_ERROR(LOG, "NO JOINTS VALUE RECEIVED.");
        return false;
    }

    RCLCPP_INFO(LOG, "knuckle = %.3f rad (expected %.3f)", q[0], expected);
    return std::abs(q[0] - expected) < tolerance;
}


int main(int argc, char** argv){

    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>(
      "lesson4",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spinner([&executor]() { executor.spin(); });

    MoveGroupInterface gripper(node, "gripper");
    
    bool ok = true;

    ok = ok && step("open gripper",     go_named(gripper, "open"));
    rclcpp::sleep_for(std::chrono::seconds(1));
    ok = ok && step("open reached",     check_position(gripper, 0.0, 0.05));
    rclcpp::sleep_for(std::chrono::seconds(1));
    ok = ok && step("close gripper",    go_named(gripper, "close"));
    rclcpp::sleep_for(std::chrono::seconds(1));
    ok = ok && step("close reached",    check_position(gripper, 0.7, 0.05));
    rclcpp::sleep_for(std::chrono::seconds(1));
    ok = ok && step("open gripper",     go_named(gripper, "open"));


    RCLCPP_INFO(LOG, ok ? "lesson 4 finished" : "lesson 4 aborted");
    rclcpp::shutdown();
    spinner.join();
    return ok ? 0 : 1;


}



