# Tests for C++ core library
enable_testing()

add_executable(test_geometry
    test_geometry.cpp
)

target_link_libraries(test_geometry PRIVATE
    grinding_core
    GTest::gtest
    GTest::gtest_main
)

target_include_directories(test_geometry PRIVATE
    ${CMAKE_SOURCE_DIR}/src/core
)

add_executable(test_kinematics
    test_kinematics.cpp
)

target_link_libraries(test_kinematics PRIVATE
    grinding_core
    GTest::gtest
    GTest::gtest_main
)

target_include_directories(test_kinematics PRIVATE
    ${CMAKE_SOURCE_DIR}/src/core
)

add_executable(test_path
    test_path.cpp
)

target_link_libraries(test_path PRIVATE
    grinding_core
    GTest::gtest
    GTest::gtest_main
)

target_include_directories(test_path PRIVATE
    ${CMAKE_SOURCE_DIR}/src/core
)

# Add tests to CTest
add_test(NAME GeometryTests COMMAND test_geometry)
add_test(NAME KinematicsTests COMMAND test_kinematics)
add_test(NAME PathTests COMMAND test_path)
