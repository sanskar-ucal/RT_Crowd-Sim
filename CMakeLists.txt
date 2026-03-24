cmake_minimum_required(VERSION 3.14)
project(RT_Crowd_Sim VERSION 1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(APPLE)
    add_definitions(-DGL_SILENCE_DEPRECATION)
endif()

# ── Dependencies ──────────────────────────────────────────────
include(FetchContent)

FetchContent_Declare(glfw
    GIT_REPOSITORY https://github.com/glfw/glfw.git
    GIT_TAG        3.3.8
)
set(GLFW_BUILD_DOCS     OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_TESTS    OFF CACHE BOOL "" FORCE)
set(GLFW_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)

FetchContent_Declare(glm
    GIT_REPOSITORY https://github.com/g-truc/glm.git
    GIT_TAG        0.9.9.8
)

FetchContent_MakeAvailable(glfw glm)
find_package(OpenGL REQUIRED)

# ── Target ────────────────────────────────────────────────────
add_executable(crowd_sim
    src/main.cpp
    src/quadtree.cpp
    src/pathfinder.cpp
    src/simulation.cpp
    src/renderer.cpp
)

target_include_directories(crowd_sim PRIVATE src)
target_link_libraries(crowd_sim PRIVATE glfw glm::glm OpenGL::GL)
