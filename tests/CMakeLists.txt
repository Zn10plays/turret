find_package(Catch2 3 REQUIRED)
include(Catch)

# turret_test(name LIBS turret_x ...): builds tests/test_<name>.cpp.
# Tests must not touch hardware, and must use port 0 and temp folders so they
# can run in parallel.
function(turret_test name)
  cmake_parse_arguments(T "" "" "LIBS" ${ARGN})
  add_executable(test_${name} test_${name}.cpp)
  target_link_libraries(test_${name} ${T_LIBS} Catch2::Catch2WithMain)
  target_compile_definitions(test_${name} PRIVATE TURRET_SOURCE_DIR="${PROJECT_SOURCE_DIR}")
  catch_discover_tests(test_${name} TEST_PREFIX "${name}: ")
endfunction()

turret_test(config LIBS turret_core)
turret_test(gimbal LIBS turret_motion)
turret_test(web_source LIBS turret_input)

# Platform: loans, network, deployment
turret_test(loan LIBS turret_core)
target_compile_definitions(test_loan PRIVATE TURRETCTL="$<TARGET_FILE:turretctl>")
add_dependencies(test_loan turretctl)
turret_test(platform LIBS turret_core)
add_test(NAME "deploy: hotspot watcher"
  COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/test_hotspot_watch.sh)
add_test(NAME "deploy: install, deploy, rollback"
  COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/test_deploy.sh $<TARGET_FILE:turretctl>)
