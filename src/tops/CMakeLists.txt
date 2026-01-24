# Kinetix TOPs/PDG Module
# Procedural Dependency Graph for task scheduling.

add_library(kinetix_tops STATIC
    PDG.cpp
    PDG.h
)

target_include_directories(kinetix_tops PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(kinetix_tops PUBLIC 
    spdlog::spdlog
)
