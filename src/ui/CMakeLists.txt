# Kinetix UI (Qt 6)
# This module contains the main window, viewport, and node editor integration.

add_library(kinetix_ui STATIC
    MainWindow.cpp
    MainWindow.h
    Parameter.cpp
    Parameter.h
    ParameterWidget.cpp
    ParameterWidget.h
    PresetManager.cpp
    PresetManager.h
    ViewportWidget.cpp
    ViewportWidget.h
)

set_target_properties(kinetix_ui PROPERTIES
    AUTOMOC ON
    AUTOUIC ON
    AUTORCC ON
)

target_include_directories(kinetix_ui PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(kinetix_ui PUBLIC 
    kinetix_graph
    kinetix_io
    Qt6::Widgets
    Qt6::OpenGL
    Qt6::OpenGLWidgets
    QtNodes::QtNodes
    nlohmann_json::nlohmann_json
)
