cmake_minimum_required(VERSION 3.18)
project(dodo_native_policy LANGUAGES CXX)

find_package(Threads REQUIRED)
find_package(Boost 1.75 REQUIRED COMPONENTS json)
find_path(ORT_INCLUDE onnxruntime_cxx_api.h HINTS "${ONNXRUNTIME_ROOT}/include" REQUIRED)
find_library(ORT_LIBRARY NAMES onnxruntime libonnxruntime.so.1
             HINTS "${ONNXRUNTIME_ROOT}/lib" REQUIRED)

add_executable(dodo_policy main.cpp policy.cpp hardware.cpp)
target_compile_features(dodo_policy PRIVATE cxx_std_20)
target_compile_options(dodo_policy PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(dodo_policy SYSTEM PRIVATE "${ORT_INCLUDE}")
target_link_libraries(dodo_policy PRIVATE "${ORT_LIBRARY}" Threads::Threads Boost::json)
