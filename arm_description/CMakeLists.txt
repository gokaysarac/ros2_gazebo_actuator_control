cmake_minimum_required(VERSION 3.8)
project(arm_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY urdf launch rviz
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # No C++ sources in this package: skip copyright and cpplint checks.
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  # Expand the xacro and validate the resulting URDF with check_urdf.
  ament_add_test(test_check_urdf
    GENERATE_RESULT_FOR_RETURN_CODE_ZERO
    COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/test/check_urdf.sh
      ${CMAKE_CURRENT_SOURCE_DIR}/urdf/arm.urdf.xacro
  )
endif()

ament_package()
