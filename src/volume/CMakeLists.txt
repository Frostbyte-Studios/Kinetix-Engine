# Kinetix Volume Module
# Sparse volume grids and Pyro FX simulation.

add_library(kinetix_volume STATIC
    Volume.cpp
    Volume.h
)

target_include_directories(kinetix_volume PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(kinetix_volume PUBLIC 
    glm::glm
    spdlog::spdlog
)
