# Kinetix Crowd Module
# Agent-based crowd simulation.

add_library(kinetix_crowd STATIC
    Crowd.cpp
    Crowd.h
)

target_include_directories(kinetix_crowd PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(kinetix_crowd PUBLIC 
    kinetix_kernel
    glm::glm
    spdlog::spdlog
)
