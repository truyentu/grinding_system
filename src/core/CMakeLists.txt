# Core Library
add_library(grinding_core STATIC
    geometry/endmill.cpp
    geometry/grinding_wheel.cpp
    geometry/intersection.cpp
    kinematics/xyza_kinematics.cpp
    kinematics/transforms.cpp
    path/endface_path.cpp
    path/path_optimizer.cpp
)

target_include_directories(grinding_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${OpenCASCADE_INCLUDE_DIR}
    ${EIGEN3_INCLUDE_DIR}
)

target_link_libraries(grinding_core PUBLIC
    ${OpenCASCADE_LIBRARIES}
    Eigen3::Eigen
)

# Set compile options
target_compile_options(grinding_core PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/W4>
    $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall -Wextra -Wpedantic>
)
