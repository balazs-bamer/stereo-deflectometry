include(GoogleTest)

# One executable per test source, all linking the same libraries.
foreach(test IN ITEMS polynomApproxAccuracyTest polynomApproxEvalTest polynomApproxYamlTest)
    add_executable(${test} ${test}.cpp)
    target_link_libraries(${test} PRIVATE
        deflectometryCore
        yaml-cpp::yaml-cpp
        GTest::gtest_main
    )
    gtest_discover_tests(${test})
endforeach()
