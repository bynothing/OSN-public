# C++ 客户端（linkfw_client.hpp，单个头文件）、示例 fleet_control 与离线自测；成像帧的读法（imaging_frames.hpp）、示例 read_sonar_frames 与离线测试。
# 依赖 Protocol Buffers 3.21.12，源码在仓库的 third-party/protobuf（不联网）。
#   cmake -S sdk/cpp -B build/sdk-cpp && cmake --build build/sdk-cpp --config Release && ctest --test-dir build/sdk-cpp -C Release
cmake_minimum_required(VERSION 3.16)
project(osn_link_cpp LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(MSVC)
    set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")
endif()

set(protobuf_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(protobuf_BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)
set(protobuf_WITH_ZLIB OFF CACHE BOOL "" FORCE)
set(protobuf_INSTALL OFF CACHE BOOL "" FORCE)
set(protobuf_MSVC_STATIC_RUNTIME ON CACHE BOOL "" FORCE)
add_subdirectory(../../third-party/protobuf ${CMAKE_CURRENT_BINARY_DIR}/protobuf EXCLUDE_FROM_ALL)

# 从 sdk/proto 生成 C++ 代码
set(PROTO_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../proto)
set(GEN_DIR ${CMAKE_CURRENT_BINARY_DIR}/gen)
file(MAKE_DIRECTORY ${GEN_DIR})
set(GENERATED)
foreach(name linkfw linkfw_participants oceansim_link)
    add_custom_command(OUTPUT ${GEN_DIR}/${name}.pb.cc ${GEN_DIR}/${name}.pb.h
        COMMAND $<TARGET_FILE:protoc> --cpp_out=${GEN_DIR} -I ${PROTO_DIR} ${PROTO_DIR}/${name}.proto
        DEPENDS ${PROTO_DIR}/${name}.proto protoc VERBATIM)
    list(APPEND GENERATED ${GEN_DIR}/${name}.pb.cc)
endforeach()
add_library(osn_link_messages STATIC ${GENERATED})
target_include_directories(osn_link_messages PUBLIC ${GEN_DIR} ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(osn_link_messages PUBLIC libprotobuf)
if(WIN32)
    target_link_libraries(osn_link_messages PUBLIC ws2_32)
endif()

add_executable(fleet_control fleet_control.cpp)
target_link_libraries(fleet_control PRIVATE osn_link_messages)

add_executable(linkfw_client_loopback_test tests/loopback_test.cpp)
target_link_libraries(linkfw_client_loopback_test PRIVATE osn_link_messages)
if(NOT WIN32)
    find_package(Threads REQUIRED)
    target_link_libraries(linkfw_client_loopback_test PRIVATE Threads::Threads)
endif()

if(MSVC)
    target_compile_options(fleet_control PRIVATE /W4 /utf-8)
    target_compile_options(linkfw_client_loopback_test PRIVATE /W4 /utf-8)
    target_compile_options(osn_link_messages PRIVATE /W1 /utf-8)
endif()

enable_testing()
foreach(case handshake control_cycle participants rejected legacy)
    add_test(NAME linkfw_client_${case} COMMAND linkfw_client_loopback_test ${case})
endforeach()

# 成像帧的读法（imaging_frames.hpp + sensor_samples.hpp，只用标准库，不要 protobuf）：示例和离线测试的输入是 sdk/samples/imaging-frames 的小样本
set(IMAGING_SAMPLE ${CMAKE_CURRENT_SOURCE_DIR}/../samples/imaging-frames)
add_executable(read_sonar_frames read_sonar_frames.cpp)
add_executable(imaging_frames_test tests/imaging_frames_test.cpp)
foreach(target read_sonar_frames imaging_frames_test)
    target_include_directories(${target} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
    if(MSVC)
        target_compile_options(${target} PRIVATE /W4 /utf-8)
    endif()
endforeach()
foreach(case record capture desktop tampered sha256)
    add_test(NAME imaging_frames_${case} COMMAND imaging_frames_test ${IMAGING_SAMPLE} ${case})
endforeach()
add_test(NAME read_sonar_frames_record COMMAND read_sonar_frames --record ${IMAGING_SAMPLE}/record --out ${CMAKE_CURRENT_BINARY_DIR}/sonar-frames)
add_test(NAME read_sonar_frames_capture COMMAND read_sonar_frames --capture ${IMAGING_SAMPLE}/capture.ndjson --out ${CMAKE_CURRENT_BINARY_DIR}/sonar-frames)
