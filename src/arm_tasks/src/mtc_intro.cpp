#include <memory>
#include <chrono>
#include <rclcpp/rclcpp.hpp>
#include <moveit/task_constructor/task.h>
#include <moveit/task_constructor/stages.h>
#include <moveit/task_constructor/solvers.h>
#include <moveit/trajectory_processing/iterative_time_parameterization.h>


namespace mtc = moveit::task_constructor;

int main(int argc, char** argv){
    rclcpp::init(argc, argv);
    auto node = std::make_shared<rclcpp::Node>(
      "mtc_intro",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));

    mtc::Task task;
    task.stages()->setName("intro task");
    task.loadRobotModel(node);


    

    auto joint_planner = std::make_shared<mtc::solvers::PipelinePlanner>(node, "ompl");
    //joint_planner->setTimeParameterization(
    //std::make_shared<trajectory_processing::IterativeParabolicTimeParameterization>());
    
    //generator
    task.add(std::make_unique<mtc::stages::CurrentState>("current"));

    auto cartesian_planner = std::make_shared<mtc::solvers::CartesianPath>();
    auto via_cartesian = std::make_unique<mtc::stages::MoveTo>("to home via Cartesian", cartesian_planner);
    via_cartesian->setGroup("ur10e_arm");
    via_cartesian->setGoal("home");
    
    
    
    
    // option A: OMPL joint-space move to "home"


    auto via_ompl = std::make_unique<mtc::stages::MoveTo>("to home via OMPL", joint_planner);
    via_ompl->setGroup("ur10e_arm");
    via_ompl->setGoal("home");

    // option B: the same goal through a different solver, to show fallback


    auto reach = std::make_unique<mtc::Fallbacks>("reach");

    reach->add(std::move(via_cartesian));
    reach->add(std::move(via_ompl));

    

    task.add(std::move(reach));

    if (task.plan()) {
      RCLCPP_INFO(node->get_logger(), "plan found with %zu solutions", task.solutions().size());
      if (task.execute(*task.solutions().front()) == moveit::core::MoveItErrorCode::SUCCESS) {
        RCLCPP_INFO(node->get_logger(), "execution succeeded");
      } else {
        RCLCPP_ERROR(node->get_logger(), "execution failed");
      }
    } else {
      RCLCPP_ERROR(node->get_logger(), "task planning failed");
    }

    rclcpp::sleep_for(std::chrono::seconds(20));
    rclcpp::shutdown();
    return 0;

}