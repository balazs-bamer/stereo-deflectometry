include(GoogleTest)

# One executable per test source, all linking the same libraries. deflectometryCore holds
# yamlHelpers.cpp and passes on Eigen (through G+Smo) and yaml-cpp, as its headers include them.
foreach(test IN ITEMS aimingOverlayTest displayTest mirrorTest polynomApproxAccuracyTest polynomApproxEvalTest
                     polynomApproxYamlTest progressTest thbSplineThreadsTest threadPoolTest timestampTest)
    add_executable(${test} ${test}.cpp)
    target_link_libraries(${test} PRIVATE
        deflectometryCore
        GTest::gtest_main
    )
    gtest_discover_tests(${test})
endforeach()
foreach(test IN ITEMS aimingOverlayTest progressTest)
    target_compile_definitions(${test} PRIVATE DEFLECTOMETRY_TEST_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}")
endforeach()

# Reads, writes, reads and writes again every .yaml file of this directory, writing into the build directory.
# Its tests are listed when ctest runs, so a new .yaml file is tested without rebuilding.
add_executable(yamlReadWriteTest yamlReadWriteTest.cpp)
target_link_libraries(yamlReadWriteTest PRIVATE
    deflectometryCore
    GTest::gtest_main
)
target_compile_definitions(yamlReadWriteTest PRIVATE
    DEFLECTOMETRY_TEST_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    DEFLECTOMETRY_TEST_BINARY_DIR="${CMAKE_CURRENT_BINARY_DIR}"
)
gtest_discover_tests(yamlReadWriteTest DISCOVERY_MODE PRE_TEST NO_PRETTY_VALUES)
