cmake_minimum_required(VERSION 3.20)
project(rockwave)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
# uncomment the following section in order to fill in
# further dependencies manually.
# find_package(<dependency> REQUIRED)

set(dependencies
  rclcpp::rclcpp
)

add_executable(rockwave src/diff_drive_node.cpp)
target_include_directories(rockwave PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_compile_features(rockwave PUBLIC c_std_17 cxx_std_20)  # Require C17 and C++20

add_executable(sim_drive src/sim_drive_node.cpp)
target_compile_features(sim_drive PUBLIC cxx_std_20)

add_executable(laser_tester src/laser_tester.cpp)
target_compile_features(laser_tester PUBLIC cxx_std_20)

target_link_libraries(rockwave PUBLIC
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
)

target_link_libraries(sim_drive PUBLIC
  rclcpp::rclcpp
  ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS}
  tf2_ros::tf2_ros
)

target_link_libraries(laser_tester PUBLIC
    rclcpp::rclcpp
    ${sensor_msgs_TARGETS}
)

install(TARGETS rockwave sim_drive laser_tester
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
