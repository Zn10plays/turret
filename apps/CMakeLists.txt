# Basler bring-up / benchmark tool
add_executable(camera_probe camera_probe.cpp)
target_link_libraries(camera_probe turret_camera)

# Command line for the service: borrow hardware, deploy, hotspot
add_executable(turretctl turretctl.cpp)
target_link_libraries(turretctl turret_core)
