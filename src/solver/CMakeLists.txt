# Kinetix Solver Module
# SOP Solver and time-dependent operations.

add_library(kinetix_solver STATIC
    SOPSolver.cpp
    SOPSolver.h
)

target_include_directories(kinetix_solver PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(kinetix_solver PUBLIC 
    kinetix_graph
    kinetix_kernel
    glm::glm
    spdlog::spdlog
)
