ament_add_gtest(robot_geometry_tests robot_geometry_tests.cpp)
target_link_libraries(robot_geometry_tests ${PROJECT_NAME})

ament_add_gtest(time_tests time_tests.cpp)
target_link_libraries(time_tests ${PROJECT_NAME})

ament_add_gtest(transforms_tests transforms_tests.cpp)
target_link_libraries(transforms_tests ${PROJECT_NAME})

ament_add_gtest(tfinfo_tests tfinfo_tests.cpp)
target_link_libraries(tfinfo_tests ${PROJECT_NAME})

ament_add_gtest(testing_tests testing_tests.cpp)
target_link_libraries(testing_tests ${PROJECT_NAME})

ament_add_gtest(diagnostics_tests diagnostics_tests.cpp)
target_link_libraries(diagnostics_tests ${PROJECT_NAME})

ament_add_gtest(navstate_tests navstate_tests.cpp)
target_link_libraries(navstate_tests ${PROJECT_NAME})

ament_add_gtest(cycles_tests cycles_tests.cpp)
target_link_libraries(cycles_tests ${PROJECT_NAME})

ament_add_gtest(diagnostics_allocation_tests diagnostics_allocation_tests.cpp)
target_link_libraries(diagnostics_allocation_tests ${PROJECT_NAME})
