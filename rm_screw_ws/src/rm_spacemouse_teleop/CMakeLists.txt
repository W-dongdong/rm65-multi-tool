cmake_minimum_required(VERSION 3.8)
project(rm_spacemouse_teleop)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(rm_ros_interfaces REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(urdf REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl_vendor REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(teleop_kinematics SHARED
  src/teleop_kinematics.cpp
)
target_include_directories(teleop_kinematics PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(teleop_kinematics
  Eigen3::Eigen
  orocos-kdl
)
ament_target_dependencies(teleop_kinematics
  urdf
  kdl_parser
  orocos_kdl_vendor
)

add_executable(spacemouse_teleop_node
  src/spacemouse_teleop_node.cpp
)
target_link_libraries(spacemouse_teleop_node
  teleop_kinematics
  yaml-cpp
)
ament_target_dependencies(spacemouse_teleop_node
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
  rm_ros_interfaces
  ament_index_cpp
)

install(TARGETS
  teleop_kinematics
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  spacemouse_teleop_node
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
  ament_add_gtest(test_teleop_kinematics test/test_teleop_kinematics.cpp)
  target_link_libraries(test_teleop_kinematics
    teleop_kinematics
  )
  ament_target_dependencies(test_teleop_kinematics
    ament_index_cpp
  )
endif()

ament_package()
