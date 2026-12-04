# Python bindings using pybind11
pybind11_add_module(py_grinding
    py_grinding.cpp
)

target_link_libraries(py_grinding PRIVATE
    grinding_core
)

target_include_directories(py_grinding PRIVATE
    ${CMAKE_SOURCE_DIR}/src/core
)

# Install Python module to package location
install(TARGETS py_grinding
    LIBRARY DESTINATION ${Python3_SITELIB}/grinding_core
)
