cmake_minimum_required(VERSION 3.20)
project(easynav_localizer)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(easynav_core REQUIRED)
find_package(easynav_common REQUIRED)
find_package(pluginlib REQUIRED)
find_package(crom_cpp REQUIRED)
find_package(crom_nav_msgs REQUIRED)
find_package(crom_geometry_msgs REQUIRED)

add_library(${PROJECT_NAME} SHARED
  src/easynav_localizer/LocalizerNode.cpp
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
  crom::nav_msgs
  crom::geometry_msgs
)

add_library(dummy_localizer SHARED
  src/easynav_localizer/DummyLocalizer.cpp
)
target_include_directories(dummy_localizer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(dummy_localizer PUBLIC
  easynav_core::easynav_core
  pluginlib::pluginlib
)

# Fault injection, for testing (see fault_injection/)
add_library(faulty_localizer SHARED
  src/easynav_localizer/fault_injection/FaultyLocalizer.cpp
)
target_include_directories(faulty_localizer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
target_link_libraries(faulty_localizer PUBLIC
  easynav_core::easynav_core
  easynav_common::easynav_common
  pluginlib::pluginlib
  crom::nav_msgs
)

install(
  DIRECTORY include/
  DESTINATION include/${PROJECT_NAME}
)

install(TARGETS
  ${PROJECT_NAME}
  dummy_localizer
  faulty_localizer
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
  dummy_localizer
)
ament_export_targets(export_${PROJECT_NAME})

pluginlib_export_plugin_description_file(easynav_core easynav_localizer_plugins.xml)

ament_export_dependencies(
  easynav_common
  easynav_core
  pluginlib
  crom_cpp
  crom_nav_msgs
  crom_geometry_msgs
)
ament_package()
