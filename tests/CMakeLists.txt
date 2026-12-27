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
turret_test(arbiter LIBS turret_input)
turret_test(ps4_source LIBS turret_input)
turret_test(motion_controller LIBS turret_motion)
if(TURRET_WITH_MOTEUS)
  turret_test(moteus_frames LIBS turret_motion moteus::cpp)
endif()
turret_test(trigger LIBS turret_trigger)
turret_test(camera_model LIBS turret_calib)
turret_test(calib_motion LIBS turret_calib)
turret_test(calib_service LIBS turret_calib)
turret_test(calib_board LIBS turret_board opencv_imgproc opencv_imgcodecs)
target_compile_definitions(test_calib_board PRIVATE TURRET_CALIBRATE="$<TARGET_FILE:turret_calibrate>")
add_dependencies(test_calib_board turret_calibrate)
turret_test(cameras LIBS turret_vision)
turret_test(track_image LIBS turret_track)
turret_test(track_filter LIBS turret_track)
turret_test(track LIBS turret_track turret_motion)

# Platform: loans, network, deployment
turret_test(loan LIBS turret_core)
target_compile_definitions(test_loan PRIVATE TURRETCTL="$<TARGET_FILE:turretctl>")
add_dependencies(test_loan turretctl)
turret_test(platform LIBS turret_core)
add_test(NAME "deploy: hotspot watcher"
  COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/test_hotspot_watch.sh)
add_test(NAME "deploy: install, deploy, rollback"
  COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/test_deploy.sh $<TARGET_FILE:turretctl>)

turret_test(web_server LIBS turret_web)

# The real turretd with simulated hardware, one test per scenario
foreach(scenario no_camera one_camera two_cameras stop motion fire track loans position)
  add_test(NAME "system: ${scenario}" COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/system_test.py
    $<TARGET_FILE:turretd> $<TARGET_FILE:turretctl> ${scenario})
endforeach()
