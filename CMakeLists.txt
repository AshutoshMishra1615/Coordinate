cmake_minimum_required(VERSION 3.10)
project(Coordinate)

set(CMAKE_CXX_STANDARD 17)

# Find packages
find_package(OpenGL REQUIRED)
find_package(glfw3 REQUIRED)

# Include directories
include_directories(
    src
    external/glad/include
    external/imgui
)

# Add sources
file(GLOB_RECURSE SRC_FILES src/*.cpp)

add_executable(Coordinate
    ${SRC_FILES}
    external/glad/src/glad.c
    external/imgui/imgui.cpp
    external/imgui/imgui_draw.cpp
    external/imgui/imgui_widgets.cpp
    external/imgui/imgui_tables.cpp
    external/imgui/backends/imgui_impl_glfw.cpp
    external/imgui/backends/imgui_impl_opengl3.cpp
)

target_link_libraries(Coordinate
    OpenGL::GL
    glfw
)

# Windows-specific link libraries for native file dialogs
if(WIN32)
    target_link_libraries(Coordinate comdlg32)
endif()