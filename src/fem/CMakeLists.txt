# Kinetix FEM Module
# Finite Element Method solver.

add_library(kinetix_fem STATIC
    FEM.cpp
    FEM.h
)

target_include_directories(kinetix_fem PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(kinetix_fem PUBLIC 
    kinetix_kernel
    glm::glm
    spdlog::spdlog
)
