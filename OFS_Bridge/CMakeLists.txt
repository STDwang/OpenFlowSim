add_library(OFS_Bridge INTERFACE)
add_library(ofs::Bridge ALIAS OFS_Bridge)

target_include_directories(OFS_Bridge
    INTERFACE
        "${CMAKE_CURRENT_SOURCE_DIR}"
)

target_link_libraries(OFS_Bridge INTERFACE ofs::Interfaces)
