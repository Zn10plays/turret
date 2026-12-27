turret_module(track tracker.cpp follower.cpp direction_filter.cpp image_tracker.cpp correlation.cpp blob.cpp window.cpp)
target_link_libraries(turret_track PUBLIC turret_core turret_input turret_calib turret_vision)
