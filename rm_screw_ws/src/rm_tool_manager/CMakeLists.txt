cmake_minimum_required(VERSION 3.8)
project(rm_tool_manager)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rm_ros_interfaces REQUIRED)
find_package(rm_screw_interfaces REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(rm_tool_manager_core SHARED
  src/tool_config.cpp
  src/modbus_rtu_bus.cpp
  src/mock_modbus_transport.cpp
  src/serial_rtu_transport.cpp
  src/rm_driver_modbus_transport.cpp
  src/esp32_screwdriver_driver.cpp
  src/tool_drivers.cpp
  src/tool_manager_node.cpp
)

target_include_directories(rm_tool_manager_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(rm_tool_manager_core
  yaml-cpp
)

ament_target_dependencies(rm_tool_manager_core
  rclcpp
  std_msgs
  rm_ros_interfaces
  rm_screw_interfaces
  ament_index_cpp
)

add_executable(tool_manager_node
  src/main.cpp
)
target_link_libraries(tool_manager_node
  rm_tool_manager_core
)

install(TARGETS
  rm_tool_manager_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  tool_manager_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config launch esp32
  DESTINATION share/${PROJECT_NAME}
)

install(FILES README.md jetson_screw_proto.md
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_modbus_bus test/test_modbus_bus.cpp)
  target_link_libraries(test_modbus_bus rm_tool_manager_core)

  ament_add_gtest(test_tool_drivers_and_safety test/test_tool_drivers_and_safety.cpp)
  target_link_libraries(test_tool_drivers_and_safety rm_tool_manager_core)

  ament_add_gtest(test_full_workflow_sim test/test_full_workflow_sim.cpp)
  target_link_libraries(test_full_workflow_sim rm_tool_manager_core)
  ament_target_dependencies(test_full_workflow_sim rclcpp std_msgs rm_ros_interfaces rm_screw_interfaces)

  ament_add_gtest(test_esp32_screwdriver test/test_esp32_screwdriver.cpp)
  target_link_libraries(test_esp32_screwdriver rm_tool_manager_core)
endif()

ament_export_include_directories(include)
ament_export_libraries(rm_tool_manager_core)
ament_export_dependencies(rclcpp std_msgs rm_ros_interfaces rm_screw_interfaces ament_index_cpp yaml-cpp)
ament_package()
