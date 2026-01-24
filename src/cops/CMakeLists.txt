# Kinetix COPs Module
# Compositing operators for image processing.

add_library(kinetix_cops STATIC
    COP.cpp
    COP.h
)

target_include_directories(kinetix_cops PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(kinetix_cops PUBLIC 
    glm::glm
    spdlog::spdlog
)
