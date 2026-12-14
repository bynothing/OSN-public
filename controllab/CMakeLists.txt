# ControlLab 的原生部分（只支持 Windows x64）：
#   oceansim_control.dll —— 控制插件（通道 PID；另含平台用的 MPC，依赖 OSQP / QDLDL，源码在 third-party/）
#   ControlRuntime.exe   —— 独立的控制进程，按 SHA-256 核对后加载上面的插件
# 一般不直接调用，用 controllab/build.ps1（它会先跑这里，再编译 C# 界面和命令行，排出可运行的目录）。
cmake_minimum_required(VERSION 3.16)
project(osn_controllab LANGUAGES C CXX)
if(NOT WIN32)
    message(FATAL_ERROR "ControlLab 只支持 Windows（界面是 WPF，ControlRuntime 用 Windows.Data.Json）。")
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>")

set(OSQP_BUILD_SHARED_LIB OFF CACHE BOOL "" FORCE)
set(OSQP_BUILD_STATIC_LIB ON CACHE BOOL "" FORCE)
set(OSQP_BUILD_DEMO_EXE OFF CACHE BOOL "" FORCE)
set(OSQP_BUILD_UNITTESTS OFF CACHE BOOL "" FORCE)
set(OSQP_ENABLE_PRINTING OFF CACHE BOOL "" FORCE)
set(OSQP_ENABLE_PROFILING OFF CACHE BOOL "" FORCE)
set(OSQP_ENABLE_INTERRUPT OFF CACHE BOOL "" FORCE)
set(OSQP_CODEGEN OFF CACHE BOOL "" FORCE)
set(OSQP_ENABLE_DERIVATIVES OFF CACHE BOOL "" FORCE)
set(OSQP_USE_LONG OFF CACHE BOOL "" FORCE)
set(FETCHCONTENT_SOURCE_DIR_QDLDL "${CMAKE_CURRENT_SOURCE_DIR}/../third-party/qdldl" CACHE PATH "" FORCE)
set(FETCHCONTENT_FULLY_DISCONNECTED ON CACHE BOOL "" FORCE)
add_subdirectory(../third-party/osqp ${CMAKE_CURRENT_BINARY_DIR}/osqp EXCLUDE_FROM_ALL)

add_library(oceansim_control SHARED plugin/control_plugin.cpp plugin/control_plugin_v2.cpp plugin/control_plugin_v3.cpp plugin/mpc_solver.cpp)
target_include_directories(oceansim_control PRIVATE plugin ../hydrodynamics/kernel/include)
target_link_libraries(oceansim_control PRIVATE osqpstatic)
target_compile_definitions(oceansim_control PRIVATE OCEAN_CONTROL_BUILD)
target_compile_options(oceansim_control PRIVATE /W4 /WX /permissive- /fp:precise /utf-8)

add_executable(ControlRuntime native/main.cpp)
target_include_directories(ControlRuntime PRIVATE native plugin ../hydrodynamics/kernel/include)
target_compile_definitions(ControlRuntime PRIVATE WIN32_LEAN_AND_MEAN NOMINMAX)
target_compile_options(ControlRuntime PRIVATE /W4 /WX /utf-8 /Zc:twoPhase- /fp:precise)
target_link_libraries(ControlRuntime PRIVATE windowsapp)
