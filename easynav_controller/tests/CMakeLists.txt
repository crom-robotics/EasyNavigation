# A controller of the tests, in a prefix of its own: found as a plugin, never installed.
set(test_prefix ${CMAKE_CURRENT_BINARY_DIR}/test_prefix)
set(test_package easynav_controller_tests)
add_library(limits_controller SHARED LimitsController.cpp)
target_link_libraries(limits_controller PUBLIC
  easynav_core::easynav_core
  pluginlib::pluginlib
)
set_target_properties(limits_controller PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${test_prefix}/lib)
file(WRITE ${test_prefix}/share/ament_index/resource_index/packages/${test_package} "")
file(WRITE
  ${test_prefix}/share/ament_index/resource_index/easynav_core__pluginlib__plugin/${test_package}
  "share/${test_package}/plugins.xml\n")
file(WRITE ${test_prefix}/share/${test_package}/package.xml
  "<?xml version=\"1.0\"?>\n<package format=\"3\"><name>${test_package}</name></package>\n")
file(WRITE ${test_prefix}/share/${test_package}/plugins.xml
  "<class_libraries><library path=\"limits_controller\">"
  "<class name=\"${test_package}/LimitsController\""
  " type=\"easynav_controller_tests::LimitsController\""
  " base_class_type=\"easynav::ControllerMethodBase\"/></library></class_libraries>\n")

ament_add_gtest(controller_node_tests controller_node_tests.cpp TIMEOUT 180
  APPEND_ENV AMENT_PREFIX_PATH=${test_prefix})
target_link_libraries(controller_node_tests easynav_controller)
add_dependencies(controller_node_tests limits_controller)

ament_add_gtest(velocity_smoother_tests velocity_smoother_tests.cpp)
target_link_libraries(velocity_smoother_tests easynav_controller)

ament_add_gtest(velocity_mux_tests velocity_mux_tests.cpp)
target_link_libraries(velocity_mux_tests easynav_controller)

ament_add_gtest(rt_allocation_tests rt_allocation_tests.cpp)
target_link_libraries(rt_allocation_tests easynav_controller)

ament_add_gtest(faulty_controller_tests faulty_controller_tests.cpp TIMEOUT 120)
target_link_libraries(faulty_controller_tests easynav_controller faulty_controller)

ament_add_gtest(command_guard_tests command_guard_tests.cpp)
target_link_libraries(command_guard_tests easynav_controller)
