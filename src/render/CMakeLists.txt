# Kinetix Render Module
# Rendering pipeline with materials, lights, and PBR.

add_library(kinetix_render STATIC
    Rendering.cpp
    Rendering.h
)

target_include_directories(kinetix_render PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(kinetix_render PUBLIC 
    kinetix_kernel
    glm::glm
    spdlog::spdlog
)
