add_library(OFS_Core INTERFACE)
add_library(ofs::Core ALIAS OFS_Core)

target_include_directories(OFS_Core
    INTERFACE
        "${CMAKE_CURRENT_SOURCE_DIR}"
)

target_compile_features(OFS_Core INTERFACE cxx_std_20)
