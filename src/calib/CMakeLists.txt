turret_module(calib camera_model.cpp calibration_file.cpp motion_solver.cpp calibration_service.cpp)
target_link_libraries(turret_calib PUBLIC turret_core PRIVATE yaml-cpp)
