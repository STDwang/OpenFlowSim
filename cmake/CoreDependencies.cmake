# 核心无头层 (L1 OFS_RoadNet) 第三方依赖：ASAM OpenDRIVE 解析库 (Apache-2.0)
include(FetchContent)
set(FETCHCONTENT_QUIET OFF)

FetchContent_Declare(
    libopendrive
    GIT_REPOSITORY https://github.com/pageldev/libOpenDRIVE.git
    GIT_TAG 0.5.0
    GIT_SHALLOW TRUE
)

FetchContent_GetProperties(libopendrive)
if(NOT libopendrive_POPULATED)
    FetchContent_Populate(libopendrive)
endif()

# 封装为静态库以避开上游 CMakeLists.txt 的 SHARED 与 CMAKE_SOURCE_DIR 路径问题
add_library(ofs_ext_opendrive STATIC
    ${libopendrive_SOURCE_DIR}/src/Geometries/Arc.cpp
    ${libopendrive_SOURCE_DIR}/src/Geometries/CubicSpline.cpp
    ${libopendrive_SOURCE_DIR}/src/Geometries/Line.cpp
    ${libopendrive_SOURCE_DIR}/src/Geometries/ParamPoly3.cpp
    ${libopendrive_SOURCE_DIR}/src/Geometries/RoadGeometry.cpp
    ${libopendrive_SOURCE_DIR}/src/Geometries/Spiral.cpp
    ${libopendrive_SOURCE_DIR}/src/Geometries/Spiral/odrSpiral.cpp
    ${libopendrive_SOURCE_DIR}/src/Junction.cpp
    ${libopendrive_SOURCE_DIR}/src/Lane.cpp
    ${libopendrive_SOURCE_DIR}/src/LaneSection.cpp
    ${libopendrive_SOURCE_DIR}/src/Mesh.cpp
    ${libopendrive_SOURCE_DIR}/src/OpenDriveMap.cpp
    ${libopendrive_SOURCE_DIR}/src/RefLine.cpp
    ${libopendrive_SOURCE_DIR}/src/Road.cpp
    ${libopendrive_SOURCE_DIR}/src/RoadMark.cpp
    ${libopendrive_SOURCE_DIR}/src/RoadNetworkMesh.cpp
    ${libopendrive_SOURCE_DIR}/src/RoadObject.cpp
    ${libopendrive_SOURCE_DIR}/src/RoadSignal.cpp
    ${libopendrive_SOURCE_DIR}/src/RoutingGraph.cpp
    ${libopendrive_SOURCE_DIR}/thirdparty/pugixml/pugixml.cpp
)

target_include_directories(ofs_ext_opendrive
    SYSTEM PUBLIC
        "${libopendrive_SOURCE_DIR}/include"
        "${libopendrive_SOURCE_DIR}/thirdparty"
)

target_compile_definitions(ofs_ext_opendrive PRIVATE _USE_MATH_DEFINES)

if(MSVC)
    # 屏蔽第三方警告，并预包含 <iterator> 兼容 libOpenDRIVE 0.5.0 在 MSVC C++20 下的头文件缺失
    target_compile_options(ofs_ext_opendrive PRIVATE /W0 /EHsc /FIiterator)
else()
    target_compile_options(ofs_ext_opendrive PRIVATE -w -include iterator)
endif()

add_library(ofs::ext_opendrive ALIAS ofs_ext_opendrive)
