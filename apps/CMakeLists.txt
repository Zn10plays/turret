# Basler bring-up / benchmark tool
add_executable(camera_probe camera_probe.cpp)
target_link_libraries(camera_probe turret_camera)
