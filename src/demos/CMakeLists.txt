# Kinetix Demos
# Interactive examples and showcases.

add_library(kinetix_demos STATIC
    ClothDemo.cpp
    ClothDemo.h
)

target_include_directories(kinetix_demos PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(kinetix_demos PUBLIC 
    kinetix_simulation
    kinetix_graph
    glm::glm
    spdlog::spdlog
)
