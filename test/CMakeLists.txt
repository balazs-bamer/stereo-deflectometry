include(GoogleTest)

add_executable(polynomApproxYamlTest polynomApproxYamlTest.cpp)
target_link_libraries(polynomApproxYamlTest PRIVATE
    deflectometryCore
    yaml-cpp::yaml-cpp
    GTest::gtest_main
)
gtest_discover_tests(polynomApproxYamlTest)
