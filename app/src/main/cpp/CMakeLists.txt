cmake_minimum_required(VERSION 3.22.1)
project(clockwork_engine LANGUAGES CXX)

add_library(clockwork_engine SHARED
    engine.cpp
    jni_bridge.cpp
)

target_compile_features(clockwork_engine PRIVATE cxx_std_17)

find_library(log-lib log)
target_link_libraries(clockwork_engine ${log-lib})
