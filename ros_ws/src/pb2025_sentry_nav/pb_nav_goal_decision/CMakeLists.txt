cmake_minimum_required(VERSION 3.8)
project(pb_nav_goal_decision)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_target_dependencies REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)

include_directories(include)

# 同一份源码同时提供组件和独立节点。
add_library(${PROJECT_NAME} SHARED
  src/goal_decision_node.cpp)
ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  rclcpp_action
  rclcpp_components
  geometry_msgs
  tf2
  ament_index_cpp
  yaml-cpp
  nav2_msgs
  std_msgs
  action_msgs
  tf2_msgs)
target_link_libraries(${PROJECT_NAME} yaml-cpp::yaml-cpp)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "pb_nav_goal_decision::GoalDecisionNode"
  EXECUTABLE goal_decision_node)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_start_localization_gate test/test_start_localization_gate.cpp)
  add_test(NAME test_start_localization_gate COMMAND test_start_localization_gate)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_verified_start_process test/test_verified_start_process.py TIMEOUT 60)
  ament_add_pytest_test(referee_match_phase test/test_referee_match_phase.py TIMEOUT 30)
endif()

if(NOT WIN32)
  ament_environment_hooks(
    "${ament_cmake_package_templates_ENVIRONMENT_HOOK_LIBRARY_PATH}")
endif()

ament_package()
