# Kinetix Simulation Module
# This module contains time-dependent solvers (DOPs equivalent).

add_library(kinetix_simulation STATIC
    FLIPSolver.cpp
    FLIPSolver.h
    FluidPhysics.cpp
    FluidPhysics.h
    POPSolver.cpp
    POPSolver.h
    RBDSolver.cpp
    RBDSolver.h
    SurfaceMesh.cpp
    SurfaceMesh.h
    VellumSolver.cpp
    VellumSolver.h
)

target_include_directories(kinetix_simulation PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

find_package(Bullet CONFIG QUIET)
if(Bullet_FOUND)
    target_link_libraries(kinetix_simulation PUBLIC 
        kinetix_graph
        kinetix_kernel
        glm::glm
        spdlog::spdlog
        ${BULLET_LIBRARIES}
    )
    target_include_directories(kinetix_simulation PUBLIC ${BULLET_INCLUDE_DIRS})
else()
    message(WARNING "Bullet Physics not found - RBD solver will not be available")
    target_link_libraries(kinetix_simulation PUBLIC 
        kinetix_graph
        kinetix_kernel
        glm::glm
        spdlog::spdlog
    )
endif()
