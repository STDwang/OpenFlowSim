add_library(OFS_Validation STATIC
    RunArtifacts.h
    RunArtifacts.cpp
)
add_library(ofs::Validation ALIAS OFS_Validation)

target_include_directories(OFS_Validation
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}"
)

target_link_libraries(OFS_Validation
    PUBLIC
        ofs::Core
)

add_executable(OFS_ScenarioRunner
    ScenarioRunnerMain.cpp
)

target_link_libraries(OFS_ScenarioRunner
    PRIVATE
        ofs::Bridge
        ofs::Simu
        ofs::Validation
)

target_compile_definitions(OFS_ScenarioRunner
    PRIVATE
        OFS_APP_VERSION="${PROJECT_VERSION}"
)
