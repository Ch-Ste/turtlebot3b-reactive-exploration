cmake_minimum_required(VERSION 3.8)
project(autopilot)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)

# Executables
add_executable(obstacle_detector src/obstacle_detector.cpp)
ament_target_dependencies(obstacle_detector rclcpp std_msgs sensor_msgs)

add_executable(movement_controller src/movement_controller.cpp)
ament_target_dependencies(movement_controller rclcpp std_msgs geometry_msgs)

add_executable(exploration_manager src/exploration_manager.cpp)
ament_target_dependencies(exploration_manager rclcpp nav_msgs std_msgs)

add_executable(frontier_explorer src/frontier_explorer.cpp)
ament_target_dependencies(frontier_explorer 
  rclcpp 
  rclcpp_action 
  nav2_msgs 
  nav_msgs 
  geometry_msgs 
  visualization_msgs 
  std_msgs)

# Install
install(TARGETS
    obstacle_detector
    movement_controller
    exploration_manager
    DESTINATION lib/${PROJECT_NAME})

install(TARGETS
    frontier_explorer
    DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
    DESTINATION share/${PROJECT_NAME})


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
