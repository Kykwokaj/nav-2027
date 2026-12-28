cmake_minimum_required(VERSION 3.16)
project(sentry_link)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(sentry_link_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBUSB REQUIRED IMPORTED_TARGET libusb-1.0)

# Shared by the nodes and the tests, not installed.
add_library(board_link STATIC src/protocol.cpp src/clock_sync.cpp src/udp_link.cpp src/usb_link.cpp)
target_include_directories(board_link PUBLIC src)
target_link_libraries(board_link PRIVATE PkgConfig::LIBUSB)
add_library(odometry STATIC src/chassis_odometry.cpp)
target_include_directories(odometry PUBLIC src)
target_link_libraries(odometry PUBLIC Eigen3::Eigen)

add_executable(sentry_link src/sentry_link_node.cpp)
target_link_libraries(sentry_link board_link rclcpp::rclcpp ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS}
  ${sentry_link_msgs_TARGETS})

add_executable(chassis_odometry src/chassis_odometry_node.cpp)
target_link_libraries(chassis_odometry odometry rclcpp::rclcpp tf2_ros::tf2_ros ${geometry_msgs_TARGETS}
  ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS})

install(TARGETS sentry_link chassis_odometry DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/fake_board.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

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
  add_unit_test(test_protocol board_link)
  add_unit_test(test_clock_sync board_link)
  add_unit_test(test_usb_link board_link)
  add_unit_test(test_odometry odometry)
  foreach(name link_udp link_drive link_receive_only link_version_mismatch link_silent_open chassis_odometry)
    add_launch_test(test/test_${name}.py TIMEOUT 60
      ENV ROS_DOMAIN_ID=71 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST)
  endforeach()
endif()

ament_package()
