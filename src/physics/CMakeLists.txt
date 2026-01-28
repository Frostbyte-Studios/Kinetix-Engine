add_library(kinetix_physics STATIC
    PhysicsWorld.cpp
    BulletConversion.cpp
)

target_include_directories(kinetix_physics PUBLIC 
    ${CMAKE_CURRENT_SOURCE_DIR}
    ${BULLET_INCLUDE_DIRS}
)

# Link Bullet Physics libraries
target_link_libraries(kinetix_physics PUBLIC
    kinetix_kernel
    ${BULLET_LIBRARIES}
    glm::glm
    spdlog::spdlog
)

target_compile_features(kinetix_physics PUBLIC cxx_std_20)
