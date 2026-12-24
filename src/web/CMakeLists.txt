turret_module(web server.cpp messages.cpp http_util.cpp boost_json.cpp)
target_link_libraries(turret_web PUBLIC turret_core turret_input PRIVATE Boost::headers)
