add_executable(OFS_SmokeTests
    SimuCoreSmokeTest.cpp
)

target_link_libraries(OFS_SmokeTests
    PRIVATE
        ofs::Simu
        ofs::Bridge
)

add_test(NAME SimuCoreSmokeTest COMMAND OFS_SmokeTests)

add_executable(OFS_TcpBridgeTests
    TcpSimBridgeTests.cpp
)

target_link_libraries(OFS_TcpBridgeTests
    PRIVATE
        ofs::Bridge
)

add_test(NAME TcpSimBridgeTests COMMAND OFS_TcpBridgeTests)

add_executable(OFS_ValidationTests
    ValidationTests.cpp
)

target_link_libraries(OFS_ValidationTests
    PRIVATE
        ofs::Validation
)

add_test(NAME ValidationTests COMMAND OFS_ValidationTests)

find_package(Python3 COMPONENTS Interpreter QUIET)
if(Python3_Interpreter_FOUND)
    add_test(
        NAME ScenarioRunnerIntegration
        COMMAND
            "${Python3_EXECUTABLE}"
            "${CMAKE_CURRENT_SOURCE_DIR}/validate_scenario_runner.py"
            --runner "$<TARGET_FILE:OFS_ScenarioRunner>"
            --scenario "${PROJECT_SOURCE_DIR}/assets/scenarios/e6_cut_in.xosc"
            --aeb-scenario "${PROJECT_SOURCE_DIR}/assets/scenarios/e6_aeb_hard_brake.xosc"
            --road-network "${PROJECT_SOURCE_DIR}/assets/maps/e6mini.xodr"
    )
    set_tests_properties(
        ScenarioRunnerIntegration
        PROPERTIES
            TIMEOUT 60
            WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}"
    )
    add_test(
        NAME ExperimentBatchIntegration
        COMMAND
            "${Python3_EXECUTABLE}"
            "${CMAKE_CURRENT_SOURCE_DIR}/validate_experiment_batch.py"
            --batch-script "${PROJECT_SOURCE_DIR}/scripts/run_experiment_batch.py"
            --runner "$<TARGET_FILE:OFS_ScenarioRunner>"
            --scenario "${PROJECT_SOURCE_DIR}/assets/scenarios/e6_cut_in.xosc"
    )
    set_tests_properties(
        ExperimentBatchIntegration
        PROPERTIES
            TIMEOUT 60
            WORKING_DIRECTORY "${PROJECT_SOURCE_DIR}"
    )
endif()
