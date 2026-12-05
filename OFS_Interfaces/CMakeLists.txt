add_library(OFS_Interfaces INTERFACE)
add_library(ofs::Interfaces ALIAS OFS_Interfaces)

target_include_directories(OFS_Interfaces
    INTERFACE
        "${CMAKE_CURRENT_SOURCE_DIR}"
)

target_link_libraries(OFS_Interfaces INTERFACE ofs::Core)
