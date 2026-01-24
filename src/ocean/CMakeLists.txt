# Kinetix Ocean Module
# FFT-based ocean simulation.

add_library(kinetix_ocean STATIC
    Ocean.cpp
    Ocean.h
)

target_include_directories(kinetix_ocean PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(kinetix_ocean PUBLIC 
    kinetix_kernel
    glm::glm
    spdlog::spdlog
)
