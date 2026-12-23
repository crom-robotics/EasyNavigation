# A plugin of each kind for the tests, in a prefix of its own: found as plugins, never installed.
set(test_prefix ${CMAKE_CURRENT_BINARY_DIR}/test_prefix)
set(test_package easynav_system_tests)
find_package(pluginlib REQUIRED)
add_library(system_test_plugins SHARED TestPlugins.cpp)
target_link_libraries(system_test_plugins PUBLIC ${PROJECT_NAME} pluginlib::pluginlib)
set_target_properties(system_test_plugins PROPERTIES LIBRARY_OUTPUT_DIRECTORY ${test_prefix}/lib)
file(WRITE ${test_prefix}/share/ament_index/resource_index/packages/${test_package} "")
file(WRITE
  ${test_prefix}/share/ament_index/resource_index/easynav_core__pluginlib__plugin/${test_package}
  "share/${test_package}/plugins.xml\n")
file(WRITE ${test_prefix}/share/${test_package}/package.xml
  "<?xml version=\"1.0\"?>\n<package format=\"3\"><name>${test_package}</name></package>\n")
set(test_classes "")
foreach(kind
    "Localizer:LocalizerMethodBase" "MapsManager:MapsManagerBase" "Planner:PlannerMethodBase"
    "Controller:ControllerMethodBase" "RecoveryManager:RecoveryManagerBase")
  string(REPLACE ":" ";" kind ${kind})
  list(GET kind 0 class)
  list(GET kind 1 base)
  string(APPEND test_classes
    "<class name=\"${test_package}/${class}\" type=\"${test_package}::${class}\""
    " base_class_type=\"easynav::${base}\"/>")
endforeach()
file(WRITE ${test_prefix}/share/${test_package}/plugins.xml
  "<class_libraries><library path=\"system_test_plugins\">${test_classes}"
  "</library></class_libraries>\n")

ament_add_gtest(goalmanager_tests goalmanager_tests.cpp TIMEOUT 300)
target_link_libraries(goalmanager_tests ${PROJECT_NAME})

ament_add_gtest(real_time_tests real_time_tests.cpp)
target_link_libraries(real_time_tests ${PROJECT_NAME})

ament_add_gtest(safety_module_tests safety_module_tests.cpp TIMEOUT 300)
target_link_libraries(safety_module_tests ${PROJECT_NAME})

ament_add_gtest(safety_channel_monitor_tests safety_channel_monitor_tests.cpp)
target_link_libraries(safety_channel_monitor_tests ${PROJECT_NAME})

ament_add_gtest(safety_devices_tests safety_devices_tests.cpp)
target_link_libraries(safety_devices_tests ${PROJECT_NAME})

ament_add_gtest(safety_channel_rt_allocation_tests safety_channel_rt_allocation_tests.cpp)
target_link_libraries(safety_channel_rt_allocation_tests ${PROJECT_NAME})

# The tests of the whole system: EasyNav with the Dummy plugins, with those of the tests or
# with the Faulty ones of each package.
foreach(test
    system_node_tests
    system_navstate_tests
    system_reconfigure_tests
    system_actions_tests
    system_lifecycle_cycle_tests
    system_lifecycle_mission_tests
    system_pause_tests
    system_velocity_smoothing_tests
    system_shutdown_request_tests
    system_robot_geometry_tests
    system_tfinfo_tests
    system_safety_mode_tests
    system_safety_mode_run_tests
    system_safety_channel_tests
    system_fault_injection_tests
    system_component_faults_tests
    system_rates_tests
    system_check_tests
    system_rt_allocation_tests)
  # (The configuration of every EasyNav configured is saved in the log directory.)
  ament_add_gtest(${test} ${test}.cpp TIMEOUT 300
    ENV ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/log
    APPEND_ENV AMENT_PREFIX_PATH=${test_prefix})
  target_link_libraries(${test} ${PROJECT_NAME} easynav_recovery::dummy_recovery_manager)
  add_dependencies(${test} system_test_plugins)
endforeach()
target_compile_definitions(system_check_tests PRIVATE
  SYSTEM_MAIN="$<TARGET_FILE:system_main>")
add_dependencies(system_check_tests system_main)
# As system_main: CROM counts what its real-time steps allocate.
crom_watch_allocations(system_rt_allocation_tests)
