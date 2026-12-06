#include <chrono>
#include <memory>
#include <string>
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <thread>
#include <vector>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>



using moveit::planning_interface::MoveGroupInterface;
using moveit::planning_interface::PlanningSceneInterface;
using moveit::core::MoveItErrorCode;

static const rclcpp::Logger LOG = rclcpp::get_logger("lesson5");

static bool go_named(MoveGroupInterface& g, const std::string& name){

    g.setStartStateToCurrentState();

    if(!g.setNamedTarget(name)){
        RCLCPP_ERROR(LOG, "NO NAMED TARGET %s", name.c_str());
        return false;
    }
    MoveGroupInterface::Plan plan;
    if (g.plan(plan) != MoveItErrorCode::SUCCESS) return false;
    return g.execute(plan) == MoveItErrorCode::SUCCESS;
}


static bool step(const char* what, bool ok){

    if (ok) RCLCPP_INFO(LOG, "OK:     %s", what);
    else    RCLCPP_ERROR(LOG, "FAILED: %s  -> stopping", what);
    return ok;
}

int main(int argc, char** argv){

    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>(
      "lesson5",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    std::thread spinner([&executor]() { executor.spin(); });

    MoveGroupInterface arm(node, "ur10e_arm");
    MoveGroupInterface gripper(node, "gripper");
    PlanningSceneInterface scene;
    arm.setMaxVelocityScalingFactor(0.2);
    arm.setMaxAccelerationScalingFactor(0.2);

    // Clean up anything left from a previous run
    arm.detachObject("box");
    scene.removeCollisionObjects({"box"});
    rclcpp::sleep_for(std::chrono::milliseconds(500));

    bool ok = true;
    ok = ok && step("open gripper", go_named(gripper, "open"));
    ok = ok && step("go home",      go_named(arm, "home"));

    // Read where the hand is at home. The box goes 20 cm in front of it.
    rclcpp::sleep_for(std::chrono::seconds(1));
    geometry_msgs::msg::Pose hand = arm.getCurrentPose("tool0").pose;

    moveit_msgs::msg::CollisionObject box;
    box.header.frame_id = arm.getPlanningFrame();
    box.id = "box";
    shape_msgs::msg::SolidPrimitive shape;
    shape.type = shape.BOX;
    shape.dimensions = {0.05, 0.05, 0.05};             // 5 cm cube
    geometry_msgs::msg::Pose box_pose = hand;
    box_pose.position.x += 0.20;                       // 20 cm in front (planning frame x)
    box.primitives.push_back(shape);
    box.primitive_poses.push_back(box_pose);
    box.operation = box.ADD;
    scene.applyCollisionObject(box);
    rclcpp::sleep_for(std::chrono::milliseconds(500)); // let the scene update
    RCLCPP_INFO(LOG, "box added at x=%.3f y=%.3f z=%.3f",
                box_pose.position.x, box_pose.position.y, box_pose.position.z);

    // Attach the box to the hand. The fingers may touch it.
    const std::vector<std::string> touch_links = {
        "robotiq_85_left_finger_tip_link",
        "robotiq_85_right_finger_tip_link",
        "robotiq_85_left_inner_knuckle_link",
        "robotiq_85_right_inner_knuckle_link",
        "robotiq_85_left_finger_link",
        "robotiq_85_right_finger_link"};
    if (ok) {
        arm.attachObject("box", "tool0", touch_links);
        rclcpp::sleep_for(std::chrono::milliseconds(500));
    }
    ok = ok && step("attach box", ok);

    ok = ok && step("open gripper", go_named(gripper, "open"));

    // Detach and remove the box from the scene
    arm.detachObject("box");
    rclcpp::sleep_for(std::chrono::milliseconds(500));
    scene.removeCollisionObjects({"box"});
    ok = ok && step("detach and remove box", true);

    ok = ok && step("go home", go_named(arm, "home"));

    RCLCPP_INFO(LOG, ok ? "lesson 5 finished" : "lesson 5 aborted");

    rclcpp::shutdown();
    spinner.join();
    return ok ? 0 : 1; 
}