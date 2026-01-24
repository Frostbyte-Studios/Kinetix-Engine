# Kinetix Geometry Kernel
# This module contains the GPU-first half-edge data structures
# and procedural geometry operators (SOPs).

add_library(kinetix_kernel STATIC
    Attribute.h
    Geometry.cpp
    Geometry.h
    HalfEdge.cpp
    HalfEdge.h
)

target_include_directories(kinetix_kernel PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(kinetix_kernel PUBLIC 
    glm::glm
    Vulkan::Vulkan
)
