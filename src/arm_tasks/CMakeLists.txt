cmake_minimum_required(VERSION 3.8)
project(arm_tasks)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 1. find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(moveit_task_constructor_core REQUIRED)

# 2. define each program, and what it links against
add_executable(lesson1 src/lesson1.cpp)
ament_target_dependencies(lesson1 rclcpp moveit_ros_planning_interface)

add_executable(cart_test src/cart_test.cpp)
ament_target_dependencies(cart_test rclcpp moveit_ros_planning_interface geometry_msgs)

add_executable(lesson2 src/lesson2.cpp)
ament_target_dependencies(lesson2 rclcpp moveit_ros_planning_interface geometry_msgs)

add_executable(lesson3 src/lesson3.cpp)
ament_target_dependencies(lesson3 rclcpp moveit_ros_planning_interface geometry_msgs)

add_executable(lesson4 src/lesson4.cpp)
ament_target_dependencies(lesson4 rclcpp moveit_ros_planning_interface geometry_msgs)

add_executable(lesson5 src/lesson5.cpp)
ament_target_dependencies(lesson5 rclcpp moveit_ros_planning_interface geometry_msgs)

add_executable(gripper_test src/gripper_test.cpp)
ament_target_dependencies(gripper_test rclcpp moveit_ros_planning_interface geometry_msgs)

add_executable(mtc_intro src/mtc_intro.cpp)
ament_target_dependencies(mtc_intro
  rclcpp
  moveit_ros_planning_interface
  moveit_task_constructor_core)

add_executable(pick_place src/pick_place.cpp)
ament_target_dependencies(pick_place rclcpp moveit_ros_planning_interface moveit_msgs shape_msgs geometry_msgs)

# 3. install: one line for all programs, one for the launch folder
install(TARGETS mtc_intro lesson5 lesson4 lesson3 lesson2 lesson1 cart_test gripper_test pick_place
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

# 4. tests (generated, safe to leave)
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()



ament_package()