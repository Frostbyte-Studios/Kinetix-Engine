# Kinetix Microsolver Module
# Modular gas microsolvers for Pyro/FLIP simulations.

add_library(kinetix_microsolver STATIC
    GasMicrosolvers.cpp
    GasMicrosolvers.h
)

target_include_directories(kinetix_microsolver PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(kinetix_microsolver PUBLIC 
    glm::glm
    spdlog::spdlog
)
