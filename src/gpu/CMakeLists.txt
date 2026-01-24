# Kinetix GPU Module
# This module contains Vulkan compute shader infrastructure.

add_library(kinetix_gpu STATIC
    GPUCompute.cpp
    GPUCompute.h
)

target_include_directories(kinetix_gpu PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(kinetix_gpu PUBLIC 
    Vulkan::Vulkan
    glm::glm
    spdlog::spdlog
)
