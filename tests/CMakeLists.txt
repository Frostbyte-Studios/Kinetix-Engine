# Kinetix Engine Tests

enable_testing()

add_executable(kinetix_tests
    test_geometry.cpp
    test_graph.cpp
)

target_link_libraries(kinetix_tests PRIVATE
    kinetix_kernel
    kinetix_graph
    spdlog::spdlog
)

add_test(NAME GeometryTests COMMAND kinetix_tests)
