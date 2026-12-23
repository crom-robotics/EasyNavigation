cmake_minimum_required(VERSION 3.20)
project(easynav_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(easynav_core REQUIRED)
find_package(easynav_common REQUIRED)
find_package(pluginlib REQUIRED)
find_package(crom_cpp REQUIRED)
find_package(crom_diagnostic_msgs REQUIRED)
find_package(crom_geometry_msgs REQUIRED)
find_package(crom_nav_msgs REQUIRED)
find_package(crom_sensor_msgs REQUIRED)
find_package(easynav_interfaces REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/easynav_controller/ControllerNode.cpp
  src/easynav_controller/VelocityMux.cpp
  src/easynav_controller/VelocitySmoother.cpp
  src/easynav_controller/safety/CommandGuard.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(${PROJECT_NAME} PUBLIC
  easynav_common::easynav_common
  easynav_core::easynav_core
  pluginlib::pluginlib
  crom::crom
  crom::diagnostic_msgs
  crom::geometry_msgs
  crom::nav_msgs
  crom::sensor_msgs
  crom::easynav_interfaces
)

add_library(dummy_controller SHARED
  src/easynav_controller/DummyController.cpp
)
target_include_directories(dummy_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(dummy_controller PUBLIC
  easynav_core::easynav_core
  pluginlib::pluginlib
  crom::geometry_msgs
)

# Fault injection, for testing (see fault_injection/)
add_library(faulty_controller SHARED
  src/easynav_controller/fault_injection/FaultyController.cpp
)
target_include_directories(faulty_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(faulty_controller PUBLIC
  easynav_core::easynav_core
  easynav_common::easynav_common
  pluginlib::pluginlib
  crom::geometry_msgs
)

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(TARGETS
  ${PROJECT_NAME}
  dummy_controller
  faulty_controller
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  add_subdirectory(tests)
endif()

ament_export_include_directories("include/${PROJECT_NAME}")
ament_export_libraries(
  ${PROJECT_NAME}
  dummy_controller
  faulty_controller
)
ament_export_targets(export_${PROJECT_NAME})

pluginlib_export_plugin_description_file(easynav_core easynav_controller_plugins.xml)

ament_export_dependencies(
  easynav_common
  easynav_core
  pluginlib
  crom_cpp
  crom_diagnostic_msgs
  crom_geometry_msgs
  crom_nav_msgs
  crom_sensor_msgs
  easynav_interfaces
)
ament_package()
