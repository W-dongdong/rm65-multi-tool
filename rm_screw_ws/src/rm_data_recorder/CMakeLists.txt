cmake_minimum_required(VERSION 3.8)
project(rm_data_recorder)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rm_ros_interfaces REQUIRED)
find_package(rm_screw_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
find_package(Threads REQUIRED)

add_library(rm_data_recorder_core SHARED
  src/gravity_compensator.cpp
  src/state_aggregator.cpp
)
target_include_directories(rm_data_recorder_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(rm_data_recorder_core
  Eigen3::Eigen
  yaml-cpp
)
ament_target_dependencies(rm_data_recorder_core
  std_msgs
  sensor_msgs
  geometry_msgs
  rm_ros_interfaces
  rm_screw_interfaces
)

add_library(folder_session_writer SHARED
  src/folder_session_writer.cpp
)
target_include_directories(folder_session_writer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(folder_session_writer
  ${OpenCV_LIBS}
  yaml-cpp
  Threads::Threads
)

add_executable(robot_state_aggregator_node
  src/robot_state_aggregator_node.cpp
)
target_link_libraries(robot_state_aggregator_node
  rm_data_recorder_core
)
ament_target_dependencies(robot_state_aggregator_node
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  rm_ros_interfaces
  rm_screw_interfaces
)

add_executable(folder_recorder_node
  src/folder_recorder_node.cpp
)
target_link_libraries(folder_recorder_node
  folder_session_writer
  yaml-cpp
)
ament_target_dependencies(folder_recorder_node
  ament_index_cpp
  rclcpp
  std_msgs
  sensor_msgs
  geometry_msgs
  rm_ros_interfaces
  rm_screw_interfaces
)

install(TARGETS
  rm_data_recorder_core
  folder_session_writer
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  robot_state_aggregator_node
  folder_recorder_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/bag_recorder_node.py
  scripts/gravity_calib_small_angle.py
  scripts/gravity_calibration_node.py
  scripts/gravity_subtract.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/gravity_calibration_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME gravity_calibration
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)

  ament_add_gtest(test_cpp_core test/test_cpp_core.cpp)
  target_link_libraries(test_cpp_core rm_data_recorder_core)

  ament_add_gtest(test_folder_recorder test/test_folder_recorder.cpp)
  target_link_libraries(test_folder_recorder
    folder_session_writer
    ${OpenCV_LIBS}
    yaml-cpp
  )

  ament_add_pytest_test(test_gravity_calibrator
    test/test_gravity_calibrator.py
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
  )
endif()

ament_package()
