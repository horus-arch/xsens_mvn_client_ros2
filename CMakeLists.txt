cmake_minimum_required(VERSION 3.16)
project(xsens_mvn_client_ros2)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(human_msgs REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(xsens_mvn_client REQUIRED)

# Every parameter is in this file: its name, its type, its default and what it means.
generate_parameter_library(xsens_mvn_parameters parameters/xsens_mvn_parameters.yaml)

add_library(${PROJECT_NAME} SHARED
  src/data_publisher.cpp
  src/diagnostics.cpp
  src/settings.cpp
  src/xsens_mvn_node.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic -Wshadow -Wnull-dereference)
target_link_libraries(${PROJECT_NAME}
  PUBLIC
    ${diagnostic_msgs_TARGETS}
    ${human_msgs_TARGETS}
    ${lifecycle_msgs_TARGETS}
    ${rcl_interfaces_TARGETS}
    ${sensor_msgs_TARGETS}
    ${std_srvs_TARGETS}
    xsens_mvn_parameters
    rclcpp::rclcpp
    rclcpp_lifecycle::rclcpp_lifecycle
    xsens_mvn_client::xsens_mvn_client
  PRIVATE
    rclcpp_components::component
)

# The program `xsens_mvn_node`. The node can also be loaded into a component container.
rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN "xsens_mvn_client_ros2::XsensMvnNode"
  EXECUTABLE xsens_mvn_node
)

install(TARGETS ${PROJECT_NAME} LIBRARY DESTINATION lib)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_cmake_ros REQUIRED)
  # Isolated: each test has a ROS domain of its own, so it never meets a node that is running. Not
  # when ROS_DOMAIN_ID is set: then they all use that one.
  foreach(name data_publisher diagnostics node settings)
    ament_add_ros_isolated_gtest(${name}_test test/unit/${name}_test.cpp TIMEOUT 60)
    target_link_libraries(${name}_test ${PROJECT_NAME})
  endforeach()
  ament_add_pytest_test(yaml_test test/unit/yaml_test.py)

  # With hardware. colcon test does not run these two: a person starts them.
  foreach(name feature_test performance_test)
    ament_add_gtest_executable(${name} test/hardware/${name}.cpp)
    target_link_libraries(${name} ${PROJECT_NAME})
    install(TARGETS ${name} DESTINATION lib/${PROJECT_NAME})
  endforeach()
endif()

ament_package()
