cmake_minimum_required(VERSION 3.8)
project(valtoryn_diff_drive)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/diff_drive_hardware.cpp
  src/drive_daemon_client.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

pluginlib_export_plugin_description_file(hardware_interface valtoryn_diff_drive.xml)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

install(FILES valtoryn_diff_drive.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME})
ament_export_dependencies(
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
)

# Unit tests (QA audit #92): the component was only built, never tested.
# Run with: colcon test --packages-select valtoryn_diff_drive
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(Threads REQUIRED)

  # Protocol contract for the drive-daemon TCP client (no ROS node needed).
  ament_add_gtest(test_drive_daemon_client test/test_drive_daemon_client.cpp)
  target_link_libraries(test_drive_daemon_client ${PROJECT_NAME} Threads::Threads)

  # Config validation and the mock backend of the ros2_control component.
  ament_add_gtest(test_diff_drive_hardware test/test_diff_drive_hardware.cpp)
  target_link_libraries(test_diff_drive_hardware ${PROJECT_NAME})
endif()

ament_package()

