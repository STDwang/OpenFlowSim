add_library(OFS_Simu STATIC
    IdmDriverModel.h
    IdmDriverModel.cpp
    VehicleGeometry.h
    SimuEngine.h
    SimuEngine.cpp
)
add_library(ofs::Simu ALIAS OFS_Simu)

target_include_directories(OFS_Simu
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}"
)

target_link_libraries(OFS_Simu
    PUBLIC
        ofs::Core
        ofs::Interfaces
        ofs::RoadNet
)
