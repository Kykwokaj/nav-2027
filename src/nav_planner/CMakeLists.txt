cmake_minimum_required(VERSION 3.16)
project(nav_planner)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rog_map REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# No ROS in here.
add_library(nav_planner_core STATIC
  src/grid.cpp src/dstar_lite.cpp src/velocity_pid.cpp src/navigator.cpp)
target_include_directories(nav_planner_core PUBLIC include)
target_compile_options(nav_planner_core PRIVATE -Wall -Wextra)
target_link_libraries(nav_planner_core PUBLIC Eigen3::Eigen)

add_library(nav_planner_live_map STATIC src/live_map.cpp)
target_include_directories(nav_planner_live_map PUBLIC include)
target_link_libraries(nav_planner_live_map PUBLIC nav_planner_core rog_map::rog_map)

add_executable(nav_planner src/nav_planner_node.cpp)
target_link_libraries(nav_planner nav_planner_core nav_planner_live_map)
ament_target_dependencies(nav_planner
  rclcpp rcl_interfaces geometry_msgs nav_msgs sensor_msgs std_msgs tf2 tf2_eigen tf2_geometry_msgs tf2_ros)

install(TARGETS nav_planner DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(GTest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  # Not ament_add_gtest: it builds gtest_vendor's older sources against the environment's headers.
  function(add_unit_test name library)
    add_executable(${name} test/${name}.cpp)
    target_link_libraries(${name} ${library} GTest::gtest_main)
    ament_add_gtest_test(${name})
  endfunction()
  add_unit_test(test_dstar_lite nav_planner_core)
  add_unit_test(test_navigator nav_planner_core)
  add_unit_test(test_live_map nav_planner_live_map)
  add_launch_test(test/test_node.launch.py TIMEOUT 90
    ENV ROS_DOMAIN_ID=72 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
        NAV_PLANNER_CONFIG=${CMAKE_CURRENT_SOURCE_DIR}/config/nav_planner.yaml)
endif()

ament_package()
