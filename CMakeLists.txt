cmake_minimum_required(VERSION 3.20)
project(turret VERSION 1.0.0 LANGUAGES C CXX)
if(POLICY CMP0144)
  cmake_policy(SET CMP0144 NEW)  # honour PYLON_ROOT (set by the pylon installer)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(TURRET_WITH_MOTEUS "Build the real motor driver (pi3hat, Raspberry Pi only)" ON)
option(TURRET_WITH_PYLON "Enable Basler cameras if the pylon SDK is found" ON)

find_package(Threads REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(Boost REQUIRED)  # Beast, Asio and JSON, header-only
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)

# Every module lists its own sources in src/<module>/CMakeLists.txt.
function(turret_module name)
  add_library(turret_${name} STATIC ${ARGN})
  target_include_directories(turret_${name} PUBLIC ${PROJECT_SOURCE_DIR}/include)
  target_compile_options(turret_${name} PRIVATE -Wall -Wextra)
  target_link_libraries(turret_${name} PUBLIC Threads::Threads)
endfunction()

add_subdirectory(src/core)
add_subdirectory(src/trigger)
add_subdirectory(src/motion)
add_subdirectory(src/input)
add_subdirectory(src/camera)
add_subdirectory(src/stream)
add_subdirectory(src/calib)
add_subdirectory(src/track)
add_subdirectory(src/web)
add_subdirectory(apps)

include(CTest)
if(BUILD_TESTING)
  add_subdirectory(tests)
endif()
