add_library(OFS_Bridge STATIC
    OpenScenarioExporter.h
    OpenScenarioExporter.cpp
    EsminiBridge.h
    EsminiBridge.cpp
)
add_library(ofs::Bridge ALIAS OFS_Bridge)

target_include_directories(OFS_Bridge
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}"
)

target_link_libraries(OFS_Bridge
    PUBLIC
        ofs::Interfaces
    PRIVATE
        ofs::ext_opendrive
)
