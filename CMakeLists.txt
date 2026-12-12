cmake_minimum_required(VERSION 3.22)

# Prefer the requested MinGW toolchain on a fresh Windows configure. Explicit
# -DCMAKE_CXX_COMPILER still wins when a caller deliberately selects another.
if(WIN32 AND NOT DEFINED CMAKE_CXX_COMPILER AND EXISTS "C:/toolchains/mingw64/bin/g++.exe")
    set(CMAKE_CXX_COMPILER "C:/toolchains/mingw64/bin/g++.exe" CACHE FILEPATH "C++ compiler")
endif()

project(PhysicsEngine VERSION 2.0.0 LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(PHYSICS2D_BUILD_DEMO "Build the SFML visualization demo" ON)
option(PHYSICS2D_BUILD_TESTS "Build the headless physics tests" ON)

add_library(physics2d
    # Math and broad phase
    src/physics/math/Math.cpp
    src/physics/collision/BroadPhase.cpp

    # Shapes, mass properties, and narrow phase
    src/physics/body/MassProperties.cpp
    src/physics/collision/Geometry.cpp
    src/physics/collision/NarrowPhase.cpp
    src/physics/collision/Shape.cpp

    # Body state and constraint systems
    src/physics/body/Body.cpp
    src/physics/constraints/Constraints.cpp

    # Dynamics and contact solving
    src/physics/dynamics/ContinuousCollision.cpp
    src/physics/dynamics/ContinuousWorld.cpp
    src/physics/dynamics/Integrator.cpp
    src/physics/dynamics/Solver.cpp

    # Queries and world orchestration
    src/physics/queries/Raycast.cpp
    src/physics/queries/WorldQueries.cpp
    src/physics/world/ContactManager.cpp
    src/physics/world/PhysicsWorld.cpp
    src/physics/world/Sleeping.cpp
    src/physics/world/WorldStep.cpp)
add_library(physics2d::physics2d ALIAS physics2d)
target_include_directories(physics2d PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_compile_features(physics2d PUBLIC cxx_std_17)
if(MSVC)
    target_compile_options(physics2d PRIVATE /W4 /permissive-)
else()
    target_compile_options(physics2d PRIVATE -Wall -Wextra -Wpedantic)
endif()

if(PHYSICS2D_BUILD_DEMO)
    if(WIN32 AND NOT SFML_DIR AND EXISTS "C:/SFML/lib/cmake/SFML/SFMLConfig.cmake")
        set(SFML_DIR "C:/SFML/lib/cmake/SFML")
    endif()
    find_package(SFML 3.1 COMPONENTS Graphics REQUIRED)
    add_executable(physics_demo
        demo/main.cpp
        demo/application/Application.cpp
        demo/application/Camera.cpp
        demo/application/DemoState.cpp
        demo/input/InputHandler.cpp
        demo/rendering/Renderer.cpp
        demo/debug/DebugRenderer.cpp
        demo/ui/UIManager.cpp
        demo/ui/Widgets.cpp
        demo/ui/Toolbar.cpp
        demo/ui/Inspector.cpp
        demo/scenes/SceneManager.cpp)
    target_link_libraries(physics_demo PRIVATE physics2d::physics2d SFML::Graphics)
    target_compile_features(physics_demo PRIVATE cxx_std_17)
    set_target_properties(physics_demo PROPERTIES
        OUTPUT_NAME "demo"
        RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
    add_custom_command(TARGET physics_demo POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E make_directory "$<TARGET_FILE_DIR:physics_demo>/assets/fonts"
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${CMAKE_CURRENT_SOURCE_DIR}/assets/fonts/Roboto.ttf"
            "$<TARGET_FILE_DIR:physics_demo>/assets/fonts/Roboto.ttf"
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${CMAKE_CURRENT_SOURCE_DIR}/assets/fonts/OFL.txt"
            "$<TARGET_FILE_DIR:physics_demo>/assets/fonts/OFL.txt"
        VERBATIM)
    if(WIN32)
        add_custom_command(TARGET physics_demo POST_BUILD
            COMMAND ${CMAKE_COMMAND} -E copy_if_different
                $<TARGET_FILE:SFML::Graphics> $<TARGET_FILE:SFML::Window> $<TARGET_FILE:SFML::System>
                "$<TARGET_FILE_DIR:physics_demo>"
            VERBATIM)
    endif()
endif()

if(PHYSICS2D_BUILD_TESTS)
    enable_testing()
    add_executable(physics_tests tests/physics_tests.cpp)
    target_link_libraries(physics_tests PRIVATE physics2d::physics2d)
    add_test(NAME physics_tests COMMAND physics_tests)
endif()
