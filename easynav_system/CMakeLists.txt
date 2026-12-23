cmake_minimum_required(VERSION 3.20)
project(easynav_system)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(easynav_common REQUIRED)
find_package(easynav_core REQUIRED)
find_package(easynav_controller REQUIRED)
find_package(easynav_localizer REQUIRED)
find_package(easynav_maps_manager REQUIRED)
find_package(easynav_planner REQUIRED)
find_package(easynav_recovery REQUIRED)
find_package(easynav_sensors REQUIRED)
find_package(easynav_interfaces REQUIRED)
find_package(crom_cpp REQUIRED)
find_package(crom_geometry_msgs REQUIRED)
find_package(crom_nav_msgs REQUIRED)
find_package(crom_std_msgs REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(Threads REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/easynav_system/SystemNode.cpp
  src/easynav_system/GoalManager.cpp
  src/easynav_system/GoalManagerClient.cpp
  src/easynav_system/RealTime.cpp
  src/easynav_system/SystemCheck.cpp
  src/easynav_system/safety/ConfigurationFingerprint.cpp
  src/easynav_system/safety/SafetyChannelMonitor.cpp
  src/easynav_system/safety/SafetyDevices.cpp
  src/easynav_system/safety/SafetySupervisor.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(${PROJECT_NAME} PUBLIC
  easynav_common::easynav_common
  easynav_core::easynav_core
  easynav_controller::easynav_controller
  easynav_localizer::easynav_localizer
  easynav_maps_manager::easynav_maps_manager
  easynav_planner::easynav_planner
  easynav_recovery::easynav_recovery
  easynav_sensors::easynav_sensors
  crom::crom
  crom::easynav_interfaces
  crom::geometry_msgs
  crom::nav_msgs
  crom::std_msgs
  OpenSSL::Crypto
  Threads::Threads
)

add_executable(system_main src/system_main.cpp)
target_link_libraries(system_main ${PROJECT_NAME})
# What its real-time steps allocate is counted and said by CROM (Schedule::on_alloc()).
crom_watch_allocations(system_main)

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(TARGETS
  ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS system_main
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY params rviz DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  add_subdirectory(tests)
endif()

ament_export_include_directories("include/${PROJECT_NAME}")
ament_export_libraries(${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME})

ament_export_dependencies(
  easynav_common
  easynav_core
  easynav_controller
  easynav_localizer
  easynav_maps_manager
  easynav_planner
  easynav_recovery
  easynav_sensors
  easynav_interfaces
  crom_cpp
  crom_geometry_msgs
  crom_nav_msgs
  crom_std_msgs
  OpenSSL
)
ament_package()
