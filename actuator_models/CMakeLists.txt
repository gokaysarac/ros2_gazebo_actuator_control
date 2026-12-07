cmake_minimum_required(VERSION 3.8)
project(actuator_models)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -Wconversion -Wshadow)
endif()

find_package(ament_cmake REQUIRED)

# Plain C++ library, no ROS dependency.
add_library(actuator_models STATIC
  src/actuator_model.cpp
  src/dc_gearmotor.cpp
  src/series_elastic_actuator.cpp
  src/pneumatic_muscle_pair.cpp
  src/factory.cpp
)
target_compile_features(actuator_models PUBLIC cxx_std_17)
# Linked into the ros2_control plugin (a shared library), so it must be position independent.
set_target_properties(actuator_models PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(actuator_models PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)
install(
  TARGETS actuator_models
  EXPORT export_actuator_models
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  foreach(test_name
      test_dc_gearmotor
      test_series_elastic_actuator
      test_pneumatic_muscle_pair
      test_factory)
    ament_add_gtest(${test_name} test/${test_name}.cpp)
    target_link_libraries(${test_name} actuator_models)
  endforeach()
endif()

ament_export_include_directories(include/${PROJECT_NAME})
ament_export_targets(export_actuator_models HAS_LIBRARY_TARGET)
ament_package()
