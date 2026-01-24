add_library(kinetix_core STATIC
    Application.cpp
    Application.h
)

target_include_directories(kinetix_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(kinetix_core PUBLIC 
    spdlog::spdlog
    Qt6::Widgets
    kinetix_ui
)
