#include <rclcpp/rclcpp.hpp>
#include <memory>
#include <thread>
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/task_constructor/stages.h>
#include <moveit/task_constructor/stages/modify_planning_scene.h>
#include <moveit_msgs/msg/collision_object.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <moveit/planning_scene_interface/planning_scene_interface.h>

namespace mtc = moveit::task_constructor;

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
      "mtc_intro",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node);
  std::thread spinner([&executor]() { executor.spin(); });

  mtc::Task task;
  task.stages()->setName("SO101 cylinder test");
  task.loadRobotModel(node);
  task.setProperty("group", "arm");
  task.setProperty("eef", "gripper");
  task.setProperty("ik_frame", "gripper_frame_link");

  task.add(std::make_unique<mtc::stages::CurrentState>("current"));

  moveit_msgs::msg::CollisionObject cylinder;
  cylinder.header.frame_id = "base_link";
  cylinder.id = "object";

  shape_msgs::msg::SolidPrimitive cyl;
  cyl.type = shape_msgs::msg::SolidPrimitive::CYLINDER;
  cyl.dimensions = {0.04, 0.02};   // {height, radius}

  geometry_msgs::msg::Pose cyl_pose;
  cyl_pose.position.x = 0.2;
  cyl_pose.position.y = 0.0;
  cyl_pose.position.z = 0.002;      // centre of the cylinder, base on z = 0
  cyl_pose.orientation.w = 1.0;

  cylinder.primitives.push_back(cyl);
  cylinder.primitive_poses.push_back(cyl_pose);
  cylinder.operation = cylinder.ADD;

  auto add_object = std::make_unique<mtc::stages::ModifyPlanningScene>("add cylinder");
  add_object->addObject(cylinder);
  task.add(std::move(add_object));

  moveit::planning_interface::PlanningSceneInterface scene;
  scene.applyCollisionObject(cylinder);
  rclcpp::sleep_for(std::chrono::milliseconds(500));

  auto sampling_planer = std::make_shared<mtc::solvers::PipelinePlanner>(node);


  auto pre_grasp = std::make_unique<mtc::stages::MoveTo>("pre-grasp", sampling_planer);
  pre_grasp -> setGroup("arm");
  pre_grasp->setIKFrame("gripper_frame_link");

  // geometry_msgs::msg::PoseStamped pose;
  // pose.header.frame_id = "base_link";
  // pose.pose.position.x = 0.225;
  // pose.pose.position.y = 0.0;
  // pose.pose.position.z = 0.075;
  // pose.pose.orientation.x = 0.024;
  // pose.pose.orientation.y = 1.0;
  // pose.pose.orientation.z = 0.0;
  // pose.pose.orientation.w = 0.002;


  // std::map<std::string, double> pre_grasp_joints = {
  //   {"shoulder_pan", -8.413467961363495e-05},
  //   {"shoulder_lift", 4.3937657028436834e-08},
  //   {"elbow_flex",    8.390655871480704e-05},
  //   {"wrist_flex", 1.513311558852279},
  //   {"wrist_roll",  -1.2384320143610293e-06}
  // };
  // pre_grasp->setGoal(pre_grasp_joints);

  
  auto allow_contact = std::make_unique<mtc::stages::ModifyPlanningScene>("allow gripper-cylinder contact");
  const auto* hand_jmg = task.getRobotModel()->getJointModelGroup("gripper");
  allow_contact->allowCollisions("object", hand_jmg->getLinkModelNamesWithCollisionGeometry(), true);
  task.add(std::move(allow_contact));


  auto grasp1 = std::make_unique<mtc::stages::MoveTo>("grasp 1", sampling_planer);

  geometry_msgs::msg::PoseStamped pose;
  pose.header.frame_id = "base_link";
  pose.pose.position.x = 0.2003391352053227;
  pose.pose.position.y = 0.0;
  pose.pose.position.z = 0.04998427502723856;
  pose.pose.orientation.x = 7.07106781e-01;
  pose.pose.orientation.y = 7.07106781e-01;
  pose.pose.orientation.z = 0.0;
  pose.pose.orientation.w = 0.0;


  grasp1 -> setIKFrame("gripper_frame_link");
  grasp1 -> setGroup("arm");
  grasp1 -> setGoal(pose);
  // task.add(std::move(pre_grasp));
  task.add(std::move(grasp1));



 

  auto cartesian_planner = std::make_shared<mtc::solvers::CartesianPath>();

  auto approach = std::make_unique<mtc::stages::MoveRelative>("approach cylinder", cartesian_planner);
  approach->properties().configureInitFrom(mtc::Stage::PARENT, {"group"});

  geometry_msgs::msg::Vector3Stamped direction;
  direction.header.frame_id = "base_link";
  direction.vector.z = -1.0;

  approach->setDirection(direction);
  approach->setMinMaxDistance(0.02, 0.03);   // roughly 8 cm
  task.add(std::move(approach));

  auto interpolation_planner = std::make_shared<mtc::solvers::JointInterpolationPlanner>();
  auto open_gripper = std::make_unique<mtc::stages::MoveTo>("open", interpolation_planner);
  open_gripper->setGroup("gripper");
  open_gripper->setGoal("open");
  task.add(std::move(open_gripper));



  auto close_gripper = std::make_unique<mtc::stages::MoveTo>("close", interpolation_planner);
  close_gripper->setGroup("gripper");
  close_gripper->setGoal("closed");
  task.add(std::move(close_gripper));

  auto attach_object = std::make_unique<mtc::stages::ModifyPlanningScene>("attach cylinder to gripper");
  attach_object->attachObject("object", "gripper_frame_link");
  task.add(std::move(attach_object));

  auto to_home = std::make_unique<mtc::stages::MoveTo>("to home", sampling_planer);
  to_home->setGroup("arm");
  to_home->setGoal("home");
  task.add(std::move(to_home));

  if (task.plan(5)) {
  RCLCPP_INFO(node->get_logger(), "plan found with %zu solutions", task.solutions().size());

  if (task.execute(*task.solutions().front()) == moveit::core::MoveItErrorCode::SUCCESS) {
    RCLCPP_INFO(node->get_logger(), "execution succeeded");
  } else {
    RCLCPP_ERROR(node->get_logger(), "execution failed");
  }
} else {
  RCLCPP_ERROR(node->get_logger(), "task planning failed");
  task.explainFailure(std::cerr);
}

  rclcpp::sleep_for(std::chrono::seconds(20));  // keep the node alive so RViz can see the scene
  rclcpp::shutdown();
  spinner.join();
  return 0;
}


// int main(int argc, char** argv)
// {
//   rclcpp::init(argc, argv);
//   auto node = std::make_shared<rclcpp::Node>(
//       "mtc_intro",
//       rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

//   rclcpp::executors::SingleThreadedExecutor executor;
//   executor.add_node(node);
//   std::thread spinner([&executor]() { executor.spin(); });

//   mtc::Task task;
//   task.stages()->setName("SO101 cylinder test");
//   task.loadRobotModel(node);
//   task.setProperty("group", "arm");
//   task.setProperty("eef", "gripper");
//   task.setProperty("ik_frame", "gripper_frame_link");

//   task.add(std::make_unique<mtc::stages::CurrentState>("current"));
//   auto sampling_planer = std::make_shared<mtc::solvers::PipelinePlanner>(node);


//   if (task.plan(5)) {
//     RCLCPP_INFO(node->get_logger(), "plan found with %zu solutions", task.solutions().size());
//     if (task.execute(*task.solutions().front()) == moveit::core::MoveItErrorCode::SUCCESS) {
//       RCLCPP_INFO(node->get_logger(), "execution succeeded");
//     } else {
//       RCLCPP_ERROR(node->get_logger(), "execution failed");
//     }
//   } else {
//     RCLCPP_ERROR(node->get_logger(), "task planning failed");
//     task.explainFailure(std::cerr);
//   }

//   rclcpp::sleep_for(std::chrono::seconds(20));  // keep the node alive so RViz can see the scene
//   rclcpp::shutdown();
//   spinner.join();
//   return 0;


// }