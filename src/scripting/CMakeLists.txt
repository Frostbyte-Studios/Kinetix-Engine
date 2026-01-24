# Kinetix Scripting Engine
# Provides Lua embedding for CPU-side node scripting via Sol2.

add_library(kinetix_scripting STATIC
    ScriptEngine.cpp
    ScriptEngine.h
)

target_include_directories(kinetix_scripting PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(kinetix_scripting PUBLIC 
    spdlog::spdlog
    # Sol2 and Lua will be provided by vcpkg
)

# Note: Sol2 is header-only but requires Lua. Add via vcpkg when building.
