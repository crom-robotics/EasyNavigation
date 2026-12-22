# A recovery manager of the tests, in a prefix of its own: found as a plugin, never installed.
set(test_prefix ${CMAKE_CURRENT_BINARY_DIR}/test_prefix)
set(test_package easynav_recovery_tests)
add_library(scripted_recovery_manager SHARED ScriptedRecoveryManager.cpp)
target_link_libraries(scripted_recovery_manager PUBLIC
  easynav_core::easynav_core
  pluginlib::pluginlib
)
set_target_properties(scripted_recovery_manager PROPERTIES
  LIBRARY_OUTPUT_DIRECTORY ${test_prefix}/lib)
file(WRITE ${test_prefix}/share/ament_index/resource_index/packages/${test_package} "")
file(WRITE
  ${test_prefix}/share/ament_index/resource_index/easynav_core__pluginlib__plugin/${test_package}
  "share/${test_package}/plugins.xml\n")
file(WRITE ${test_prefix}/share/${test_package}/package.xml
  "<?xml version=\"1.0\"?>\n<package format=\"3\"><name>${test_package}</name></package>\n")
file(WRITE ${test_prefix}/share/${test_package}/plugins.xml
  "<class_libraries><library path=\"scripted_recovery_manager\">"
  "<class name=\"${test_package}/ScriptedRecoveryManager\""
  " type=\"easynav_recovery_tests::ScriptedRecoveryManager\""
  " base_class_type=\"easynav::RecoveryManagerBase\"/></library></class_libraries>\n")

ament_add_gtest(recovery_manager_node_tests recovery_manager_node_tests.cpp
  APPEND_ENV AMENT_PREFIX_PATH=${test_prefix})
target_link_libraries(recovery_manager_node_tests easynav_recovery dummy_recovery_manager)
add_dependencies(recovery_manager_node_tests scripted_recovery_manager)
