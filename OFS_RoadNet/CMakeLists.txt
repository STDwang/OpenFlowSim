add_library(OFS_RoadNet STATIC
    SpatialHashGrid.h
    SpatialHashGrid.cpp
)
add_library(ofs::RoadNet ALIAS OFS_RoadNet)

target_include_directories(OFS_RoadNet
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}"
)

target_link_libraries(OFS_RoadNet PUBLIC ofs::Core)
