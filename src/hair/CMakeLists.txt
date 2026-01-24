# Kinetix Hair Module
# Hair/Fur generation, grooming, and simulation.

add_library(kinetix_hair STATIC
    Hair.cpp
    Hair.h
)

target_include_directories(kinetix_hair PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(kinetix_hair PUBLIC 
    kinetix_kernel
    glm::glm
    spdlog::spdlog
)
