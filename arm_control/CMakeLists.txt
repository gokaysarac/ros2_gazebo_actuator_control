cmake_minimum_required(VERSION 3.8)
project(arm_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wconversion -Wshadow)
endif()

set(THIS_PACKAGE_INCLUDE_DEPENDS
  actuator_models
  control_msgs
  controller_interface
  hardware_interface
  pluginlib
  rclcpp
  rclcpp_lifecycle
  realtime_tools
  std_msgs
)

find_package(ament_cmake REQUIRED)
foreach(dependency IN ITEMS ${THIS_PACKAGE_INCLUDE_DEPENDS})
  find_package(${dependency} REQUIRED)
endforeach()

# ROS-free control core (PID, gravity model): also reused by the MCU firmware.
add_library(arm_control_core STATIC
  src/pid.cpp
  src/arm_gravity_model.cpp
)
target_compile_features(arm_control_core PUBLIC cxx_std_17)
set_target_properties(arm_control_core PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(arm_control_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

# ros2_control controller plugin
add_library(arm_control SHARED
  src/arm_pid_controller.cpp
)
target_compile_features(arm_control PUBLIC cxx_std_17)
target_link_libraries(arm_control PUBLIC
  arm_control_core
  actuator_models::actuator_models
  ${control_msgs_TARGETS}
  ${std_msgs_TARGETS}
  controller_interface::controller_interface
  hardware_interface::hardware_interface
  pluginlib::pluginlib
  rclcpp::rclcpp
  rclcpp_lifecycle::rclcpp_lifecycle
  realtime_tools::realtime_tools
)
pluginlib_export_plugin_description_file(controller_interface arm_control_plugins.xml)

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)
install(
  TARGETS arm_control_core arm_control
  EXPORT export_arm_control
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_gmock REQUIRED)
  find_package(controller_manager REQUIRED)
  find_package(ros2_control_test_assets REQUIRED)

  ament_add_gtest(test_pid test/test_pid.cpp)
  target_link_libraries(test_pid arm_control_core)

  ament_add_gtest(test_arm_gravity_model test/test_arm_gravity_model.cpp)
  target_link_libraries(test_arm_gravity_model arm_control_core)

  ament_add_gmock(test_load_arm_pid_controller test/test_load_arm_pid_controller.cpp)
  target_link_libraries(test_load_arm_pid_controller
    controller_manager::controller_manager
    ros2_control_test_assets::ros2_control_test_assets
  )
endif()

ament_export_include_directories(include/${PROJECT_NAME})
ament_export_targets(export_arm_control HAS_LIBRARY_TARGET)
ament_export_dependencies(${THIS_PACKAGE_INCLUDE_DEPENDS})
ament_package()
