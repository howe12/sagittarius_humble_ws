cmake_minimum_required(VERSION 3.5)
project(sgr_ros_control)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++14
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(sagittarius_common_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)

add_library(
  ${PROJECT_NAME}
  SHARED
  src/sgr_hardware_interface.cpp
)

target_include_directories(
  ${PROJECT_NAME}
  PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(
  ${PROJECT_NAME}
)

ament_target_dependencies(
  ${PROJECT_NAME}
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  sagittarius_common_msgs
  sensor_msgs
)

pluginlib_export_plugin_description_file(hardware_interface sgr_ros_control.xml)

install(
  DIRECTORY
    include/
  DESTINATION
    include
)

install(
  TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gmock REQUIRED)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ros2_control_test_assets REQUIRED)

  ament_add_gmock(test_load_sgr_hardware_interface test/test_load_sgr_hardware_interface.cpp)
  target_include_directories(test_load_sgr_hardware_interface PRIVATE include)
  ament_target_dependencies(
    test_load_sgr_hardware_interface
    pluginlib
    hardware_interface
    ros2_control_test_assets
  )

  ament_add_gtest(
    test_sgr_safety_utils
    test/test_sgr_safety_utils.cpp
  )
  target_include_directories(test_sgr_safety_utils PRIVATE include)

  ament_add_gtest(
    test_sgr_hardware_layout
    test/test_sgr_hardware_layout.cpp
  )
  target_include_directories(test_sgr_hardware_layout PRIVATE include)
  target_link_libraries(test_sgr_hardware_layout ${PROJECT_NAME})
  ament_target_dependencies(
    test_sgr_hardware_layout
    hardware_interface
    pluginlib
    rclcpp
    rclcpp_lifecycle
    sagittarius_common_msgs
    sensor_msgs
  )

  ament_add_gtest(
    test_sgr_startup_no_motion
    test/test_sgr_startup_no_motion.cpp
  )
  target_include_directories(test_sgr_startup_no_motion PRIVATE include)
  target_link_libraries(test_sgr_startup_no_motion ${PROJECT_NAME})
  ament_target_dependencies(
    test_sgr_startup_no_motion
    hardware_interface
    pluginlib
    rclcpp
    rclcpp_lifecycle
    sagittarius_common_msgs
    sensor_msgs
  )
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME})

ament_export_dependencies(
  hardware_interface
  pluginlib
  rclcpp
)

ament_package()
