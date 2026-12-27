turret_module(core atomic_file.cpp config.cpp log.cpp state.cpp
  loan_broker.cpp network_nm.cpp sd_notify.cpp)
target_link_libraries(turret_core PUBLIC yaml-cpp)
