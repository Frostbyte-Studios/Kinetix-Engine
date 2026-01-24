# Kinetix Engine Tests
enable_testing()

# Geometry Tests
add_executable(test_geometry test_geometry.cpp)
target_link_libraries(test_geometry PRIVATE kinetix_kernel spdlog::spdlog)
add_test(NAME GeometryTests COMMAND test_geometry)

# Graph Tests
add_executable(test_graph test_graph.cpp)
target_link_libraries(test_graph PRIVATE kinetix_graph spdlog::spdlog)
add_test(NAME GraphTests COMMAND test_graph)
