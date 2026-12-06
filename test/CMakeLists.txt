include(GoogleTest)

# One executable per test source, all linking the same libraries. deflectometryCore holds
# yamlHelpers.cpp and passes on Eigen (through G+Smo) and yaml-cpp, as its headers include them.
foreach(test IN ITEMS polynomApproxAccuracyTest polynomApproxEvalTest polynomApproxYamlTest)
    add_executable(${test} ${test}.cpp)
    target_link_libraries(${test} PRIVATE
        deflectometryCore
        GTest::gtest_main
    )
    gtest_discover_tests(${test})
endforeach()
