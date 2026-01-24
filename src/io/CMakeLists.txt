# Kinetix I/O Module
# File import/export for various 3D formats.

add_library(kinetix_io STATIC
    FileIO.cpp
    FileIO.h
)

target_include_directories(kinetix_io PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(kinetix_io PUBLIC 
    kinetix_kernel
    glm::glm
    spdlog::spdlog
)
