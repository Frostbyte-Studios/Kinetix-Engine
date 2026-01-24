# Kinetix VOP Module
# Visual Operators for shader and attribute manipulation.

add_library(kinetix_vop STATIC
    VOPNodes.cpp
    VOPNodes.h
)

target_include_directories(kinetix_vop PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(kinetix_vop PUBLIC 
    glm::glm
    spdlog::spdlog
)
