# A localizer of the tests, in a prefix of its own: found as a plugin, never installed.
set(test_prefix ${CMAKE_CURRENT_BINARY_DIR}/test_prefix)
set(test_package easynav_localizer_tests)
add_library(pose_localizer SHARED PoseLocalizer.cpp)
target_link_libraries(pose_localizer PUBLIC
  easynav_core::easynav_core
  pluginlib::pluginlib
)
set_target_properties(pose_localizer PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${test_prefix}/lib)
file(WRITE ${test_prefix}/share/ament_index/resource_index/packages/${test_package} "")
file(WRITE
  ${test_prefix}/share/ament_index/resource_index/easynav_core__pluginlib__plugin/${test_package}
  "share/${test_package}/plugins.xml\n")
file(WRITE ${test_prefix}/share/${test_package}/package.xml
  "<?xml version=\"1.0\"?>\n<package format=\"3\"><name>${test_package}</name></package>\n")
file(WRITE ${test_prefix}/share/${test_package}/plugins.xml
  "<class_libraries><library path=\"pose_localizer\">"
  "<class name=\"${test_package}/PoseLocalizer\" type=\"easynav_localizer_tests::PoseLocalizer\""
  " base_class_type=\"easynav::LocalizerMethodBase\"/></library></class_libraries>\n")

ament_add_gtest(localizer_node_tests localizer_node_tests.cpp
  APPEND_ENV AMENT_PREFIX_PATH=${test_prefix})
target_link_libraries(localizer_node_tests easynav_localizer)
add_dependencies(localizer_node_tests pose_localizer)

ament_add_gtest(faulty_localizer_tests faulty_localizer_tests.cpp)
target_link_libraries(faulty_localizer_tests easynav_localizer faulty_localizer)
