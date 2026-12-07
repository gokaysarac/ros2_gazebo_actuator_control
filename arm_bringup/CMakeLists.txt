cmake_minimum_required(VERSION 3.8)
project(arm_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  # Smoke test of the full stack (headless Gazebo, controllers, PC and virtual MCU).
  # Starts a simulation twice, so it gets a long timeout.
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_sim_smoke.py TIMEOUT 600)
endif()

ament_package()
