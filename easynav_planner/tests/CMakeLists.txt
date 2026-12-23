# A planner of the tests, in a prefix of its own: found as a plugin, never installed.
set(test_prefix ${CMAKE_CURRENT_BINARY_DIR}/test_prefix)
set(test_package easynav_planner_tests)
add_library(path_planner SHARED PathPlanner.cpp)
target_link_libraries(path_planner PUBLIC
  easynav_core::easynav_core
  pluginlib::pluginlib
  crom::nav_msgs
)
set_target_properties(path_planner PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${test_prefix}/lib)
file(WRITE ${test_prefix}/share/ament_index/resource_index/packages/${test_package} "")
file(WRITE
  ${test_prefix}/share/ament_index/resource_index/easynav_core__pluginlib__plugin/${test_package}
  "share/${test_package}/plugins.xml\n")
file(WRITE ${test_prefix}/share/${test_package}/package.xml
  "<?xml version=\"1.0\"?>\n<package format=\"3\"><name>${test_package}</name></package>\n")
file(WRITE ${test_prefix}/share/${test_package}/plugins.xml
  "<class_libraries><library path=\"path_planner\">"
  "<class name=\"${test_package}/PathPlanner\""
  " type=\"easynav_planner_tests::PathPlanner\""
  " base_class_type=\"easynav::PlannerMethodBase\"/></library></class_libraries>\n")

ament_add_gtest(planner_node_tests planner_node_tests.cpp
  APPEND_ENV AMENT_PREFIX_PATH=${test_prefix})
target_link_libraries(planner_node_tests easynav_planner)
add_dependencies(planner_node_tests path_planner)

ament_add_gtest(planner_path_check_tests planner_path_check_tests.cpp
  APPEND_ENV AMENT_PREFIX_PATH=${test_prefix})
target_link_libraries(planner_path_check_tests easynav_planner)
add_dependencies(planner_path_check_tests path_planner)

ament_add_gtest(faulty_planner_tests faulty_planner_tests.cpp)
target_link_libraries(faulty_planner_tests easynav_planner faulty_planner)
