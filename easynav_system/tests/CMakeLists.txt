ament_add_gtest(goalmanager_tests goalmanager_tests.cpp TIMEOUT 300)
target_link_libraries(goalmanager_tests ${PROJECT_NAME})

ament_add_gtest(system_node_tests system_node_tests.cpp TIMEOUT 300)
target_link_libraries(system_node_tests
  ${PROJECT_NAME} easynav_recovery::dummy_recovery_manager)

ament_add_gtest(stringviews_tests stringviews_tests.cpp TIMEOUT 300)
target_link_libraries(stringviews_tests ${PROJECT_NAME})

ament_add_gtest(system_reconfigure_tests system_reconfigure_tests.cpp TIMEOUT 300)
target_link_libraries(system_reconfigure_tests
  ${PROJECT_NAME} easynav_recovery::dummy_recovery_manager)
