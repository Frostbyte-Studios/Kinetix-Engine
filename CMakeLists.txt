cmake_minimum_required(VERSION 3.25)
project(Kinetix VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# --- Options ---
option(KINETIX_BUILD_TESTS "Build unit tests" ON)
option(KINETIX_USE_VULKAN "Use Vulkan for GPU compute" ON)

# --- Find Packages ---
find_package(Vulkan REQUIRED)
find_package(Qt6 REQUIRED COMPONENTS Widgets OpenGL OpenGLWidgets)
find_package(nlohmann_json REQUIRED)
find_package(sol2 REQUIRED)
find_package(Lua REQUIRED)
find_package(Bullet REQUIRED)

# --- Third-party libraries (via submodules/vcpkg) ---
add_subdirectory(external/glm)
add_subdirectory(external/spdlog)
add_subdirectory(external/nodeeditor)

# --- Core Engine Library ---
add_subdirectory(src/core)
add_subdirectory(src/kernel)
add_subdirectory(src/sops)
add_subdirectory(src/vop)
add_subdirectory(src/gpu)
add_subdirectory(src/graph)
add_subdirectory(src/scripting)
add_subdirectory(src/simulation)
add_subdirectory(src/physics)
add_subdirectory(src/volume)
add_subdirectory(src/demos)
add_subdirectory(src/render)
add_subdirectory(src/io)
add_subdirectory(src/solver)
add_subdirectory(src/microsolver)
add_subdirectory(src/crowd)
add_subdirectory(src/hair)
add_subdirectory(src/kinefx)
add_subdirectory(src/terrain)
add_subdirectory(src/ocean)
add_subdirectory(src/tops)
add_subdirectory(src/chops)
add_subdirectory(src/cops)
add_subdirectory(src/karma)
add_subdirectory(src/apex)
add_subdirectory(src/fem)
add_subdirectory(src/ui)

# --- Main Application ---
add_executable(kinetix src/main.cpp)
target_link_libraries(kinetix PRIVATE 
    kinetix_core
    kinetix_kernel
    kinetix_graph
    kinetix_ui
    Qt6::Widgets
    Qt6::OpenGLWidgets
    Vulkan::Vulkan
)

# --- Shader Compilation ---
find_program(GLSL_VALIDATOR glslangValidator)
if(GLSL_VALIDATOR)
    file(GLOB_RECURSE SHADER_SOURCES "${CMAKE_CURRENT_SOURCE_DIR}/shaders/*.comp")
    foreach(SHADER ${SHADER_SOURCES})
        get_filename_component(FILE_WE ${SHADER} NAME_WE)
        set(SPV_FILE "${CMAKE_CURRENT_SOURCE_DIR}/shaders/${FILE_WE}.spv")
        
        add_custom_command(
            OUTPUT ${SPV_FILE}
            COMMAND ${GLSL_VALIDATOR} -V ${SHADER} -o ${SPV_FILE}
            DEPENDS ${SHADER}
            COMMENT "Compiling shader ${FILE_NAME}"
        )
        list(APPEND SPV_FILES ${SPV_FILE})
    endforeach()
    
    add_custom_target(kinetix_shaders ALL DEPENDS ${SPV_FILES})
    add_dependencies(kinetix kinetix_shaders)
else()
    message(WARNING "glslangValidator not found. Shaders will not be auto-compiled.")
endif()

# --- Tests ---
if(KINETIX_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
