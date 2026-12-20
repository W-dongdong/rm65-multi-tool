cmake_minimum_required(VERSION 3.8)
project(rm_task_orchestrator)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rm_ros_interfaces REQUIRED)
find_package(rm_screw_interfaces REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(urdf REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl_vendor REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(ruckig REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/TrajectoryRecordControl.srv"
  "srv/TrajectoryReplayControl.srv"
)

add_library(scurve_trajectory_planner SHARED
  src/scurve_trajectory_planner.cpp
)
target_include_directories(scurve_trajectory_planner PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(scurve_trajectory_planner
  ruckig::ruckig
  Eigen3::Eigen
  orocos-kdl
  yaml-cpp
)
ament_target_dependencies(scurve_trajectory_planner
  urdf
  kdl_parser
  orocos_kdl_vendor
)

add_executable(trajectory_recorder_replayer_node
  src/trajectory_recorder_replayer_node.cpp
)
target_link_libraries(trajectory_recorder_replayer_node
  scurve_trajectory_planner
  yaml-cpp
)
ament_target_dependencies(trajectory_recorder_replayer_node
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
  rm_ros_interfaces
  rm_screw_interfaces
  ament_index_cpp
)

rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} "rosidl_typesupport_cpp"
)
target_link_libraries(trajectory_recorder_replayer_node "${cpp_typesupport_target}")

add_executable(plan_waypoints_cli
  src/plan_waypoints_cli.cpp
)
target_link_libraries(plan_waypoints_cli
  scurve_trajectory_planner
  yaml-cpp
)
ament_target_dependencies(plan_waypoints_cli
  ament_index_cpp
)

install(TARGETS
  scurve_trajectory_planner
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  trajectory_recorder_replayer_node
  plan_waypoints_cli
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(FILES README.md
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_scurve_planner test/test_scurve_planner.cpp)
  target_link_libraries(test_scurve_planner
    scurve_trajectory_planner
  )
  ament_target_dependencies(test_scurve_planner
    ament_index_cpp
  )
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
