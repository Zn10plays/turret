turret_module(motion gimbal.cpp sim_motor_bus.cpp motor_bus.cpp position_guard.cpp motion_controller.cpp)
target_link_libraries(turret_motion PUBLIC turret_core turret_input turret_trigger)

if(TURRET_WITH_MOTEUS)
  # Pinned: the commits this was tested with. Update on purpose, then retest.
  include(FetchContent)
  FetchContent_Declare(moteus GIT_REPOSITORY https://github.com/mjbots/moteus.git
    GIT_TAG 4cd0e77024365dd932548fc55caccc3ac83d5699)
  FetchContent_Declare(pi3hat GIT_REPOSITORY https://github.com/mjbots/pi3hat.git
    GIT_TAG 12ab9afffaabdacba5a99b106552db962a08a502)
  FetchContent_MakeAvailable(moteus pi3hat)

  target_sources(turret_motion PRIVATE moteus_bus.cpp moteus_frames.cpp)
  target_compile_definitions(turret_motion PRIVATE TURRET_WITH_MOTEUS)
  # The internal target on purpose: pi3hat::pi3hat pulls its self-registering
  # transport into every program, and we do not use that transport.
  target_link_libraries(turret_motion PRIVATE pi3hat_internal moteus::cpp)
endif()
