# Basler bring-up / benchmark tool
add_executable(camera_probe camera_probe.cpp)
target_link_libraries(camera_probe turret_camera)

# Command line for the service: borrow hardware, deploy, hotspot
add_executable(turretctl turretctl.cpp)
target_link_libraries(turretctl turret_core)

# Lens calibration from pictures of a checkerboard
add_executable(turret_calibrate turret_calibrate.cpp)
target_link_libraries(turret_calibrate turret_board opencv_imgcodecs)

# The service
add_executable(turretd turretd.cpp)
target_link_libraries(turretd turret_web turret_track turret_calib turret_vision turret_motion turret_input turret_core)
execute_process(COMMAND git -C ${PROJECT_SOURCE_DIR} describe --always --dirty
  OUTPUT_VARIABLE _version OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
if(NOT _version)
  set(_version ${PROJECT_VERSION})
endif()
set_source_files_properties(turretd.cpp PROPERTIES COMPILE_DEFINITIONS TURRET_VERSION="${_version}")
