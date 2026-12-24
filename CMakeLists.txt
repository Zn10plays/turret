cmake_minimum_required(VERSION 3.20)
project(turret CXX)
if(POLICY CMP0144)
  cmake_policy(SET CMP0144 NEW)  # honour PYLON_ROOT (set by the pylon installer)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

# set(FETCHCONTENT_QUIET OFF)

include(FetchContent)
FetchContent_Declare(
  moteus
  GIT_REPOSITORY https://github.com/mjbots/moteus.git
  GIT_TAG main
)

FetchContent_Declare(
  pi3hat
  GIT_REPOSITORY https://github.com/mjbots/pi3hat
  GIT_TAG master
)

FetchContent_MakeAvailable(moteus pi3hat)

find_package(Threads REQUIRED)

# pigpio (main camera PWM)
find_library(PIGPIO_LIBRARY NAMES pigpio REQUIRED)
find_library(RT_LIBRARY NAMES rt REQUIRED)

# ---------------------------------------------------------------------
# Basler pylon SDK (optional). Without it the camera code builds as a stub.
# ---------------------------------------------------------------------
option(TURRET_WITH_PYLON "Enable Basler cameras if the pylon SDK is found" ON)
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

# ---------------------------------------------------------------------
# Camera library (vendor-neutral interface + Basler + stereo rig)
# ---------------------------------------------------------------------
add_library(turret_camera STATIC
  src/camera/camera.cpp
  src/camera/basler_camera.cpp
  src/camera/stereo_rig.cpp
  src/camera/vision.cpp
)
target_include_directories(turret_camera PUBLIC include)
target_link_libraries(turret_camera PUBLIC Threads::Threads)
if(TURRET_PYLON_FOUND)
  target_compile_definitions(turret_camera PRIVATE TURRET_HAVE_PYLON)
  target_include_directories(turret_camera PRIVATE ${TURRET_PYLON_INCLUDES})
  target_link_libraries(turret_camera PRIVATE ${TURRET_PYLON_LIBS})
endif()

# ---------------------------------------------------------------------
# Browser view + snapshots (OpenCV for JPEG/PNG)
# ---------------------------------------------------------------------
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
add_library(turret_stream STATIC
  src/stream/frame_convert.cpp
  src/stream/snapshot_writer.cpp
  src/stream/web_view.cpp
)
target_include_directories(turret_stream PUBLIC include ${OpenCV_INCLUDE_DIRS})
target_link_libraries(turret_stream PUBLIC turret_camera ${OpenCV_LIBS} Threads::Threads)

# ---------------------------------------------------------------------
# Main executable
# ---------------------------------------------------------------------
add_executable(turret
  src/main.cpp
  src/gimbal.cpp
  src/main_camera.cpp
)
target_include_directories(turret PRIVATE include /usr/local/include)
# Lets constants.h find folders in the repo (e.g. snapshots/).
target_compile_definitions(turret PRIVATE TURRET_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
target_link_libraries(turret
  turret_stream
  turret_camera
  moteus::cpp
  pi3hat::pi3hat
  ${PIGPIO_LIBRARY}
  ${RT_LIBRARY}
  Threads::Threads
)

# Camera bring-up / benchmark tool
add_executable(camera_probe tools/camera_probe.cpp)
target_link_libraries(camera_probe turret_camera)

# Camera-only browser view (no gimbal / controller / root needed)
add_executable(camera_view tools/camera_view.cpp)
target_compile_definitions(camera_view PRIVATE TURRET_SOURCE_DIR="${CMAKE_SOURCE_DIR}")
target_link_libraries(camera_view turret_stream)
