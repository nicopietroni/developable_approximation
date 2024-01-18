cmake_minimum_required(VERSION 3.1)
project(developable_statistics)

# Set the C++ standard to C++17
set(CMAKE_CXX_STANDARD 17)

if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE "Release" CACHE STRING "Build type" FORCE)
endif()

set(IMGUI_DIR "../extern/imgui/" CACHE INTERNAL "")
set(GLEWPATH "../extern/glew-2.1.0/" CACHE INTERNAL "")
set(TRACEFIELD_DIR = "../extern/TracingFieldLib/include" CACHE INTERNAL "")
set(EIGENPATH  = "../extern/TracingFieldLib/external_lib/eigen-3.4.0/" CACHE INTERNAL "")
set(DIRECTIONALPATH  = "../extern/TracingFieldLib/external_lib/Directional/include/" CACHE INTERNAL "")
set(IGLLIB  = "../extern/TracingFieldLib/external_lib/libigl/include/" CACHE INTERNAL "")
set(BROWS_DIR  = "../extern/TracingFieldLib/external_lib/FileBrowser/" CACHE INTERNAL "")
set(DEVELOPABLE_DIR = "../developable_include/" CACHE INTERNAL "")

include_directories(${TRACEFIELD_DIR})
include_directories(${IMGUI_DIR})
include_directories(${IMGUI_DIR}/backends)
# include_directories(/opt/homebrew/include)
include_directories(${GLEWPATH}/include)
include_directories(${EIGENPATH})
include_directories(${DIRECTIONALPATH})
include_directories(${IGLLIB})
include_directories(${BROWS_DIR})
include_directories(${DEVELOPABLE_DIR})


add_executable(${PROJECT_NAME} main.cpp
               ${IMGUI_DIR}/imgui.cpp
               ${IMGUI_DIR}/imgui_demo.cpp
               ${IMGUI_DIR}/imgui_draw.cpp
               ${IMGUI_DIR}/imgui_tables.cpp
               ${IMGUI_DIR}/imgui_widgets.cpp
               ${IMGUI_DIR}/backends/imgui_impl_glfw.cpp
               ${IMGUI_DIR}/backends/imgui_impl_opengl2.cpp
               ../extern/TracingFieldLib/external_lib/FileBrowser/ImGuiFileBrowser.cpp
               ${GLEWPATH}/src/glew.c)


target_link_libraries(${PROJECT_NAME}
GL
glfw
GLU
)
# target_link_libraries(${PROJECT_NAME}
#     "-framework OpenGL"
#     "-framework Cocoa"
#     "-framework IOKit"
#     "-framework CoreVideo"
#     "-L/opt/homebrew/lib"
#     "-lglfw"
# )
