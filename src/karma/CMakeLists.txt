# Kinetix Karma Module
# Production path tracer.

add_library(kinetix_karma STATIC
    Karma.cpp
    Karma.h
)

target_include_directories(kinetix_karma PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(kinetix_karma PUBLIC 
    kinetix_kernel
    kinetix_render
    glm::glm
    spdlog::spdlog
)
