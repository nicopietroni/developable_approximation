TEMPLATE = app
CONFIG += app_bundle c++11
CONFIG -= qt

TARGET = developable_decomposer

TRACEFIELD_DIR = "../../TracingFieldLib/include"
IMGUI_DIR  = "/Users/134750/Desktop/imgui/"
GLEWPATH   = "/Users/134750/Desktop/code/lib/glew"
IGLLIB    = ../../TracingFieldLib/external_lib/libigl/include/
EIGENPATH  = "../../TracingFieldLib/external_lib/eigen-3.4.0/"
DIRECTIONALPATH = "../../TracingFieldLib/external_lib/Directional/include/"
CLIPPERPATH = ./external/Clipper/
TRIANGLEPATH  = ./external/triangle/

INCLUDEPATH += $$IMGUI_DIR
INCLUDEPATH += $$TRACEFIELD_DIR
INCLUDEPATH += $$IMGUI_DIR/backends
INCLUDEPATH += /opt/homebrew/include
INCLUDEPATH += $$GLEWPATH/include
INCLUDEPATH += $$GEOLIB_DIR
INCLUDEPATH += $$EIGENPATH
INCLUDEPATH += $$IGLLIB
INCLUDEPATH += $$DIRECTIONALPATH
INCLUDEPATH += $$BROWS_DIR
INCLUDEPATH += $$CLIPPERPATH
INCLUDEPATH += $$TRIANGLEPATH

SOURCES = main.cpp
SOURCES += $$IMGUI_DIR/imgui.cpp $$IMGUI_DIR/imgui_demo.cpp $$IMGUI_DIR/imgui_draw.cpp $$IMGUI_DIR/imgui_tables.cpp $$IMGUI_DIR/imgui_widgets.cpp
SOURCES += $$IMGUI_DIR/backends/imgui_impl_glfw.cpp $$IMGUI_DIR/backends/imgui_impl_opengl2.cpp
SOURCES += $$GLEWPATH/src/glew.c
SOURCES += &&CLIPPERPATH/clipper.cpp
HEADERS += ../developable_include/developable_contraints.h
HEADERS += ../developable_include/developable_approximation.h
HEADERS += ../developable_include/developable_statistics.h
HEADERS += ../developable_include/developable_patch.h
HEADERS += ../developable_include/developable_remesh.h
HEADERS += ../developable_include/developability_decomposition_conditions.h

HEADERS += $$TRACEFIELD_DIR/solve/least_squares_lin_constraint_solver.h

HEADERS += CMakeLists.txt

LIBS += -framework OpenGL -framework Cocoa -framework IOKit -framework CoreVideo
LIBS += -L/opt/homebrew/lib -lglfw

