add_executable(OFS_SmokeTests
    SimuCoreSmokeTest.cpp
)

target_link_libraries(OFS_SmokeTests
    PRIVATE
        ofs::Simu
        ofs::Bridge
)

add_test(NAME SimuCoreSmokeTest COMMAND OFS_SmokeTests)
