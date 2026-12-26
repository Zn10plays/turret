turret_module(calib camera_model.cpp calibration_file.cpp motion_solver.cpp calibration_service.cpp)
target_link_libraries(turret_calib PUBLIC turret_core PRIVATE yaml-cpp)

# Checkerboards, for turret_calibrate only: turretd shall not need calib3d.
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs calib3d aruco)
turret_module(board board.cpp)
target_link_libraries(turret_board PUBLIC turret_calib opencv_core PRIVATE opencv_imgproc opencv_calib3d opencv_aruco)
