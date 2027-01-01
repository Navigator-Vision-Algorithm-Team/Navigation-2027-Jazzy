cmake_minimum_required(VERSION 3.10)
project(small_gicp_relocalization)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

## By adding -Wall and -Werror, the compiler does not ignore warnings anymore,
## enforcing cleaner code.
add_definitions(-Wall -Werror)

## Export compile commands for clangd
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

#######################
## Find dependencies ##
#######################

find_package(ament_cmake_auto REQUIRED)
find_package(OpenMP REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
ament_auto_find_build_dependencies()

###########
## Build ##
###########

ament_auto_add_library(${PROJECT_NAME} SHARED
  DIRECTORY src
)

target_link_libraries(${PROJECT_NAME} OpenMP::OpenMP_CXX Eigen3::Eigen yaml-cpp::yaml-cpp)

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN small_gicp_relocalization::SmallGicpRelocalizationNode
  EXECUTABLE ${PROJECT_NAME}_node
)

#############
## Testing ##
#############

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_gtest(test_birth_map test/test_birth_map.cpp)
  target_include_directories(test_birth_map PRIVATE include)
  target_link_libraries(test_birth_map Eigen3::Eigen yaml-cpp::yaml-cpp)

  add_executable(test_birth_registration test/test_birth_registration.cpp)
  target_include_directories(test_birth_registration PRIVATE include)
  target_link_libraries(test_birth_registration PRIVATE Eigen3::Eigen yaml-cpp::yaml-cpp)
  add_test(NAME birth_registration COMMAND test_birth_registration)

  add_executable(test_startup_quality test/test_startup_quality.cpp)
  target_include_directories(test_startup_quality PRIVATE include)
  add_test(NAME startup_quality COMMAND test_startup_quality)

  ament_add_pytest_test(verified_localization test/test_verified_localization.py TIMEOUT 50)
  set(ament_cmake_clang_format_CONFIG_FILE "${CMAKE_SOURCE_DIR}/.clang-format")
  find_package(ament_lint_auto REQUIRED)
  list(APPEND AMENT_LINT_AUTO_EXCLUDE
    ament_cmake_uncrustify
    ament_cmake_flake8
  )
  ament_lint_auto_find_test_dependencies()
endif()

#############
## Install ##
#############

ament_auto_package(
  INSTALL_TO_SHARE
  launch
)
