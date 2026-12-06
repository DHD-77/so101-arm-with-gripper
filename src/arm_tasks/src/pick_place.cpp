#include <chrono>
#include <memory>
#include <string>
#include <thread>
#include <vector>
#include <rclcpp/rclcpp.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>

using moveit::planning_interface::MoveGroupInterface;
using moveit::planning_interface::PlanningSceneInterface;
using moveit::core::MoveItErrorCode;

static const rclcpp::Logger LOG = rclcpp::get_logger("pick_place");

// ---- numbers to tune (metres, relative to the home hand pose) ----
static const double DESCENT    = 0.30;  // how far below home the grasp height is
static const double APPROACH   = 0.15;  // height above grasp for pre-grasp / pre-place
static const double FINGER_LEN = 0.14;  // tool0 to the middle of the closed fingers
static const double BOX_SIZE   = 0.05;
static const double PLACE_DX   = 0.0;   // place spot offset from pick spot
static const double PLACE_DY   = 0.25;

// ---- helpers: each returns true only if the motion really happened ----
static bool go_named(MoveGroupInterface& g, const std::string& name)
{
  g.setStartStateToCurrentState();
  g.setNamedTarget(name);
  MoveGroupInterface::Plan plan;
  if (g.plan(plan) != MoveItErrorCode::SUCCESS) return false;
  return g.execute(plan) == MoveItErrorCode::SUCCESS;
}

static bool go_pose(MoveGroupInterface& g, const geometry_msgs::msg::Pose& p)
{
  g.setStartStateToCurrentState();
  g.setPoseTarget(p, "tool0");
  MoveGroupInterface::Plan plan;
  if (g.plan(plan) != MoveItErrorCode::SUCCESS) return false;
  return g.execute(plan) == MoveItErrorCode::SUCCESS;
}

static bool go_line(MoveGroupInterface& g, const geometry_msgs::msg::Pose& p)
{
  g.setStartStateToCurrentState();
  std::vector<geometry_msgs::msg::Pose> waypoints{p};
  moveit_msgs::msg::RobotTrajectory traj;
  double fraction = g.computeCartesianPath(waypoints, 0.01, 0.0, traj);
  if (fraction < 0.99) {
    RCLCPP_ERROR(LOG, "Straight line only %.1f%% possible, not moving", fraction * 100.0);
    return false;
  }
  return g.execute(traj) == MoveItErrorCode::SUCCESS;
}

static bool step(const char* what, bool ok)
{
  if (ok) RCLCPP_INFO(LOG, "OK:     %s", what);
  else    RCLCPP_ERROR(LOG, "FAILED: %s  -> stopping", what);
  return ok;
}

static void pause(double s) { rclcpp::sleep_for(std::chrono::milliseconds(int(s * 1000))); }

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
      "pick_place",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() { executor.spin(); });

  MoveGroupInterface arm(node, "ur10e_arm");
  MoveGroupInterface gripper(node, "gripper");
  PlanningSceneInterface scene;
  arm.setMaxVelocityScalingFactor(0.2);
  arm.setMaxAccelerationScalingFactor(0.2);

  // Clean up anything left in the scene by a previous run
  arm.detachObject("box");
  scene.removeCollisionObjects({"box"});
  pause(0.5);

  bool ok = true;
  ok = ok && step("open gripper", go_named(gripper, "open"));
  ok = ok && step("go home",      go_named(arm, "home"));
  if (!ok) { rclcpp::shutdown(); spinner.join(); return 1; }

  // Where is the hand at home? All other poses are built from this one,
  // so the hand orientation (pointing down) never changes.
  pause(1.0);
  geometry_msgs::msg::Pose home = arm.getCurrentPose("tool0").pose;
  RCLCPP_INFO(LOG, "home tool0: x=%.3f y=%.3f z=%.3f",
              home.position.x, home.position.y, home.position.z);

  auto at = [&](double dx, double dy, double z) {
    geometry_msgs::msg::Pose p = home;
    p.position.x += dx; p.position.y += dy; p.position.z = z;
    return p;
  };
  const double grasp_z = home.position.z - DESCENT;
  const auto pre_pick  = at(0, 0, grasp_z + APPROACH);
  const auto pick      = at(0, 0, grasp_z);
  const auto pre_place = at(PLACE_DX, PLACE_DY, grasp_z + APPROACH);
  const auto place     = at(PLACE_DX, PLACE_DY, grasp_z);

  // Put the box where the fingers will be when the hand is at the pick pose
  moveit_msgs::msg::CollisionObject box;
  box.header.frame_id = arm.getPlanningFrame();
  box.id = "box";
  shape_msgs::msg::SolidPrimitive shape;
  shape.type = shape.BOX;
  shape.dimensions = {BOX_SIZE, BOX_SIZE, BOX_SIZE};
  geometry_msgs::msg::Pose box_pose = pick;
  box_pose.position.z = grasp_z - FINGER_LEN;
  box.primitives.push_back(shape);
  box.primitive_poses.push_back(box_pose);
  box.operation = box.ADD;
  scene.applyCollisionObject(box);
  pause(0.5);
  RCLCPP_INFO(LOG, "box centre z=%.3f (if below 0 it is under the robot base: fine in sim)",
              box_pose.position.z);

  const std::vector<std::string> touch_links = {
    "robotiq_85_base_link",
    "robotiq_85_left_knuckle_link",  "robotiq_85_right_knuckle_link",
    "robotiq_85_left_finger_link",   "robotiq_85_right_finger_link",
    "robotiq_85_left_inner_knuckle_link", "robotiq_85_right_inner_knuckle_link",
    "robotiq_85_left_finger_tip_link",    "robotiq_85_right_finger_tip_link"};

  ok = ok && step("above the box",
                go_line(arm, pre_pick) || go_pose(arm, pre_pick));
  ok = ok && step("descend to the box",   go_line(arm, pick));
  if (ok) { arm.attachObject("box", "tool0", touch_links); pause(0.5); }
  ok = ok && step("close gripper",        go_named(gripper, "close"));
  ok = ok && step("lift",                 go_line(arm, pre_pick));
  ok = ok && step("above the place spot",
                go_line(arm, pre_place) || go_pose(arm, pre_place));
  ok = ok && step("descend to place",     go_line(arm, place));
  ok = ok && step("open gripper",         go_named(gripper, "open"));
  if (ok) { arm.detachObject("box"); pause(0.5); }
  ok = ok && step("retreat up",           go_line(arm, pre_place));
  ok = ok && step("go home",              go_named(arm, "home"));

  RCLCPP_INFO(LOG, ok ? "Pick and place finished" : "Pick and place aborted");
  rclcpp::shutdown();
  spinner.join();
  return ok ? 0 : 1;
}