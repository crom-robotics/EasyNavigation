# A maps manager of the tests, in a prefix of its own: found as a plugin, never installed.
set(test_prefix ${CMAKE_CURRENT_BINARY_DIR}/test_prefix)
set(test_package easynav_maps_manager_tests)
add_library(grid_maps_manager SHARED GridMapsManager.cpp)
target_link_libraries(grid_maps_manager PUBLIC
  easynav_core::easynav_core
  pluginlib::pluginlib
)
set_target_properties(grid_maps_manager PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${test_prefix}/lib)
file(WRITE ${test_prefix}/share/ament_index/resource_index/packages/${test_package} "")
file(WRITE
  ${test_prefix}/share/ament_index/resource_index/easynav_core__pluginlib__plugin/${test_package}
  "share/${test_package}/plugins.xml\n")
file(WRITE ${test_prefix}/share/${test_package}/package.xml
  "<?xml version=\"1.0\"?>\n<package format=\"3\"><name>${test_package}</name></package>\n")
file(WRITE ${test_prefix}/share/${test_package}/plugins.xml
  "<class_libraries><library path=\"grid_maps_manager\">"
  "<class name=\"${test_package}/GridMapsManager\""
  " type=\"easynav_maps_manager_tests::GridMapsManager\""
  " base_class_type=\"easynav::MapsManagerBase\"/></library></class_libraries>\n")

ament_add_gtest(maps_manager_node_tests maps_manager_node_tests.cpp
  APPEND_ENV AMENT_PREFIX_PATH=${test_prefix})
target_link_libraries(maps_manager_node_tests easynav_maps_manager)
add_dependencies(maps_manager_node_tests grid_maps_manager)

ament_add_gtest(faulty_maps_manager_tests faulty_maps_manager_tests.cpp
  APPEND_ENV AMENT_PREFIX_PATH=${test_prefix})
target_link_libraries(faulty_maps_manager_tests easynav_maps_manager faulty_maps_manager)
add_dependencies(faulty_maps_manager_tests grid_maps_manager)
