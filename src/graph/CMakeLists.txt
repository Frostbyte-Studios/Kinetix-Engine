# Kinetix Graph System (The "Cooker")
# This module contains the DAG, Node, and Dirty Bit propagation logic.

add_library(kinetix_graph STATIC
    Node.cpp
    Node.h
    RigidBodyNode.cpp
    Graph.cpp
    Graph.h
    Link.h
)

target_include_directories(kinetix_graph PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(kinetix_graph PUBLIC 
    kinetix_kernel 
    kinetix_gpu
    kinetix_physics
    spdlog::spdlog
    sol2::sol2
    ${LUA_LIBRARIES}
)
target_include_directories(kinetix_graph PRIVATE ${LUA_INCLUDE_DIR})
