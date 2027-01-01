cmake_minimum_required(VERSION 3.14)
project(pacsim)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(generate_parameter_library REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(yaml-cpp REQUIRED)

rosidl_generate_interfaces(
  ${PROJECT_NAME}
  "msg/StampedScalar.msg"
  "msg/FrontSteering.msg"
  "msg/Wheels.msg"
  "msg/Landmark.msg"
  "msg/PerceptionDetections.msg"
  "msg/GNSS.msg"
  "msg/Track.msg"
  "srv/ClockTriggerAbsolute.srv"
  "srv/ClockTriggerRelative.srv"
  DEPENDENCIES
    builtin_interfaces
    geometry_msgs
    std_msgs
)

generate_parameter_library(pacsim_node_params src/pacsim_node_params.yaml)

add_executable(pacsim_node
  src/competitionLogic.cpp
  src/configParser.cpp
  src/pacsim.cpp
  src/pacsim_node.cpp
  src/pacsim_node_main.cpp
  src/quaternion.cpp
  src/reportWriter.cpp
  src/ros2Helpers.cpp
  src/sensorModels/gnssSensor.cpp
  src/sensorModels/imuSensor.cpp
  src/sensorModels/perceptionSensor.cpp
  src/sensorModels/scalarValueSensor.cpp
  src/sensorModels/wheelsSensor.cpp
  src/track/gripMap.cpp
  src/track/trackLoader.cpp
  src/transform.cpp
  src/types.cpp
)
ament_target_dependencies(pacsim_node
  geometry_msgs rclcpp rosgraph_msgs sensor_msgs std_msgs std_srvs tf2 tf2_ros visualization_msgs)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
target_include_directories(pacsim_node PRIVATE include)
target_link_libraries(pacsim_node pacsim_node_params Eigen3::Eigen yaml-cpp "${cpp_typesupport_target}")
ament_export_dependencies(rosidl_default_runtime)

install(TARGETS pacsim_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch tracks DESTINATION share/${PROJECT_NAME})
# Keep the original data paths for standalone consumers.
install(DIRECTORY tracks/ DESTINATION tracks/${PROJECT_NAME} FILES_MATCHING PATTERN "*.yaml")
install(DIRECTORY config/ DESTINATION config/${PROJECT_NAME} FILES_MATCHING PATTERN "*.yaml")
# The xacro references all wheel meshes directly under urdf.
install(DIRECTORY urdf/ DESTINATION share/${PROJECT_NAME}/urdf PATTERN "Tires" EXCLUDE)
install(DIRECTORY urdf/Tires/ DESTINATION share/${PROJECT_NAME}/urdf)
if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_track_limits test/test_track_limits.cpp
    src/competitionLogic.cpp src/track/trackLoader.cpp src/types.cpp src/quaternion.cpp
    WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}")
  target_include_directories(test_track_limits PRIVATE include)
  ament_target_dependencies(test_track_limits rclcpp)
  target_link_libraries(test_track_limits Eigen3::Eigen yaml-cpp)
  ament_add_pytest_test(test_paused_shutdown test/test_paused_shutdown.py TIMEOUT 45)
endif()

ament_package()
