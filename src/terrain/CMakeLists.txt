# Kinetix Terrain Module
# Heightfield terrain with erosion.

add_library(kinetix_terrain STATIC
    Heightfield.cpp
    Heightfield.h
)

target_include_directories(kinetix_terrain PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(kinetix_terrain PUBLIC 
    kinetix_kernel
    glm::glm
    spdlog::spdlog
)
