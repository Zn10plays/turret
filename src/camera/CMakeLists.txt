turret_module(camera camera.cpp basler_camera.cpp sim_camera.cpp sim_scene.cpp camera_driver.cpp stereo_rig.cpp frame_hub.cpp upright_camera.cpp)
target_link_libraries(turret_camera PUBLIC turret_core turret_calib)
target_include_directories(turret_camera PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(turret_camera PRIVATE opencv_core opencv_imgproc)   # sim_scene, upright_camera

# Basler pylon SDK (optional). Without it BaslerCamera builds as a stub.
set(TURRET_PYLON_FOUND OFF)
if(TURRET_WITH_PYLON)
  # pylon >= 7 ships a CMake package.
  find_package(pylon QUIET HINTS $ENV{PYLON_ROOT} /opt/pylon)
  if(pylon_FOUND)
    set(TURRET_PYLON_FOUND ON)
    set(TURRET_PYLON_LIBS pylon::pylon)
  else()
    # Older pylon: use the pylon-config script.
    find_program(PYLON_CONFIG pylon-config HINTS $ENV{PYLON_ROOT}/bin /opt/pylon/bin)
    if(PYLON_CONFIG)
      execute_process(COMMAND ${PYLON_CONFIG} --cflags-only-I OUTPUT_VARIABLE _pylon_inc OUTPUT_STRIP_TRAILING_WHITESPACE)
      execute_process(COMMAND ${PYLON_CONFIG} --libs-rpath OUTPUT_VARIABLE _pylon_rpath OUTPUT_STRIP_TRAILING_WHITESPACE)
      execute_process(COMMAND ${PYLON_CONFIG} --libs OUTPUT_VARIABLE _pylon_libs OUTPUT_STRIP_TRAILING_WHITESPACE)
      string(REPLACE "-I" "" _pylon_inc "${_pylon_inc}")
      separate_arguments(TURRET_PYLON_INCLUDES UNIX_COMMAND "${_pylon_inc}")
      separate_arguments(_pylon_rpath UNIX_COMMAND "${_pylon_rpath}")
      separate_arguments(_pylon_libs UNIX_COMMAND "${_pylon_libs}")
      set(TURRET_PYLON_LIBS ${_pylon_rpath} ${_pylon_libs})
      set(TURRET_PYLON_FOUND ON)
    endif()
  endif()
endif()
message(STATUS "turret: Basler pylon support: ${TURRET_PYLON_FOUND}")
if(TURRET_PYLON_FOUND)
  target_compile_definitions(turret_camera PRIVATE TURRET_HAVE_PYLON)
  target_include_directories(turret_camera SYSTEM PRIVATE ${TURRET_PYLON_INCLUDES})
  target_link_libraries(turret_camera PRIVATE ${TURRET_PYLON_LIBS})
endif()

# What turretd uses. Separate because it sits on top of both turret_camera and
# turret_stream (which itself needs turret_camera).
turret_module(vision camera_manager.cpp orientation_store.cpp preset_store.cpp)
target_link_libraries(turret_vision PUBLIC turret_core turret_camera turret_stream)
