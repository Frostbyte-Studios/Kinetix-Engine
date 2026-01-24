# Kinetix APEX Module
# Procedural rigging system.

add_library(kinetix_apex STATIC
    APEX.cpp
    APEX.h
)

target_include_directories(kinetix_apex PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(kinetix_apex PUBLIC 
    kinetix_kinefx
    glm::glm
    spdlog::spdlog
)
