# Kinetix UI (Qt 6)
# This module contains the main window, viewport, and node editor integration.

# --- Dear ImGui + ImGuizmo Integration ---
set(IMGUI_DIR ${CMAKE_SOURCE_DIR}/external/imgui)
set(IMGUIZMO_DIR ${CMAKE_SOURCE_DIR}/external/imguizmo)

add_library(imgui_lib STATIC
    ${IMGUI_DIR}/imgui.cpp
    ${IMGUI_DIR}/imgui_draw.cpp
    ${IMGUI_DIR}/imgui_tables.cpp
    ${IMGUI_DIR}/imgui_widgets.cpp
    ${IMGUI_DIR}/backends/imgui_impl_opengl2.cpp
    ${IMGUIZMO_DIR}/ImGuizmo.cpp
)
target_include_directories(imgui_lib PUBLIC 
    ${IMGUI_DIR}
    ${IMGUI_DIR}/backends
    ${IMGUIZMO_DIR}
)
find_package(OpenGL REQUIRED)
target_link_libraries(imgui_lib PUBLIC OpenGL::GL)

# --- Kinetix UI Library ---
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
    ImGuiQt.cpp
    ImGuiQt.h
)

set_target_properties(kinetix_ui PROPERTIES
    AUTOMOC ON
    AUTOUIC ON
    AUTORCC ON
)

# Include imgui directories directly for MOC compatibility
target_include_directories(kinetix_ui PUBLIC 
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${IMGUI_DIR}
    ${IMGUIZMO_DIR}
)
target_link_libraries(kinetix_ui PUBLIC 
    kinetix_graph
    kinetix_io
    imgui_lib
    Qt6::Widgets
    Qt6::OpenGL
    Qt6::OpenGLWidgets
    QtNodes::QtNodes
    nlohmann_json::nlohmann_json
)
