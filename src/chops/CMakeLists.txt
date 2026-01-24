# Kinetix CHOPs Module
# Channel operators for animation and audio.

add_library(kinetix_chops STATIC
    CHOP.cpp
    CHOP.h
)

target_include_directories(kinetix_chops PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(kinetix_chops PUBLIC 
    spdlog::spdlog
)
