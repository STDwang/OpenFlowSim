cmake_minimum_required(VERSION 3.24)

project(OpenFlowSim
    VERSION 0.1.0
    DESCRIPTION "Autonomous Driving 3D Interactive Traffic Flow Simulator & Co-Simulation Bridge"
    LANGUAGES C CXX
)

# 强制 C++20，关闭编译器私有扩展
set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# 统一输出目录，方便调试与打包
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")

# 编译选项开关
option(OFS_BUILD_EDITOR "构建 3D 交互编辑器 (GLFW + OpenGL 4.5 + Dear ImGui)" OFF)
option(OFS_BUILD_TESTS "构建单元测试与性能基准" ON)

# MSVC UTF-8 源码编码与高警告级别
if(MSVC)
    add_compile_options(/utf-8 /W4 /permissive-)
else()
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 严格按五层单向依赖顺序加载子模块
# L0: 基础底座与纯抽象接口
add_subdirectory(OFS_Core)
add_subdirectory(OFS_Interfaces)

# L1: 标准路网 (OpenDRIVE) 与空间索引
include(cmake/CoreDependencies.cmake)
add_subdirectory(OFS_RoadNet)

# L2: 确定性多线程仿真内核 (无头可独立运行)
add_subdirectory(OFS_Simu)

# L3: 自动驾驶仿真桥接 (OpenSCENARIO / esmini / CARLA)
add_subdirectory(OFS_Bridge)

# L3: 无头场景验证与运行产物
add_subdirectory(OFS_Validation)

# L4: 现代 OpenGL 4.5 渲染与 3D 编辑器 (按需开启，确保核心内核永远可无头编译)
if(OFS_BUILD_EDITOR)
    include(cmake/Dependencies.cmake)
    add_subdirectory(OFS_Render)
    add_subdirectory(OFS_Editor)
endif()

# 单元测试与无头压测
if(OFS_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
