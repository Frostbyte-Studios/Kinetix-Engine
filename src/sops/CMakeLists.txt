# Kinetix SOPs Module
# Surface Operators for geometry manipulation.

add_library(kinetix_sops STATIC
    ModelingSOPs.cpp
    ModelingSOPs.h
)

target_include_directories(kinetix_sops PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(kinetix_sops PUBLIC 
    kinetix_graph
    kinetix_kernel
    glm::glm
    spdlog::spdlog
)
