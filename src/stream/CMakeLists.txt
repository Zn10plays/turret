turret_module(stream frame_convert.cpp frame_note.cpp snapshot_writer.cpp video_encoder.cpp)
target_include_directories(turret_stream PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(turret_stream PUBLIC turret_core turret_camera ${OpenCV_LIBS})
