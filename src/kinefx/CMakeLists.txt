# Kinetix KineFX Module
# Procedural rigging with IK solvers and animation.

add_library(kinetix_kinefx STATIC
    KineFX.cpp
    KineFX.h
)

target_include_directories(kinetix_kinefx PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(kinetix_kinefx PUBLIC 
    kinetix_kernel
    glm::glm
    spdlog::spdlog
)
