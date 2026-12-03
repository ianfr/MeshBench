cmake_minimum_required(VERSION 3.21)
project(MeshBench VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)

option(MESHBENCH_BUILD_TESTS "Build unit tests" ON)

find_package(Qt6 REQUIRED COMPONENTS Concurrent Widgets OpenGLWidgets)
find_package(Boost 1.70 REQUIRED)
# Ubuntu's VTK config imports VTK::mpi whose link interface references
# MPI::MPI_C, so locate MPI first (no-op where VTK was built without MPI).
find_package(MPI QUIET)
find_package(VTK REQUIRED COMPONENTS
  CommonCore
  CommonDataModel
  FiltersSources
  FiltersCore
  FiltersExtraction
  IOGeometry
  IOImage
  RenderingCore
  RenderingOpenGL2
  RenderingAnnotation
  InteractionStyle
  InteractionWidgets
  GUISupportQt
  RenderingQt
)
find_package(CGAL REQUIRED)
find_package(OpenMP)
if(OpenMP_CXX_FOUND)
  message(STATUS "MeshBench: OpenMP enabled (${OpenMP_CXX_VERSION})")
endif()

# Gmsh is required: the GUI's primitive/remesh operations and the MCP-only
# low-level CAD session tools use its C++ API directly.
#
# NB: we link the libgmsh file directly rather than the gmsh::shared imported
# target, whose INTERFACE_LINK_LIBRARIES names .so dev symlinks (OpenCASCADE
# TK*, metis, GLU) that are not installed here. The versioned runtime libs
# those names resolve to are present, so direct linking works.
find_library(MESHBENCH_GMSH_LIB NAMES gmsh REQUIRED)
find_path(MESHBENCH_GMSH_INCLUDE NAMES gmsh.h REQUIRED)
message(STATUS "MeshBench: Gmsh required and found (${MESHBENCH_GMSH_LIB})")

add_library(meshbench_geometry STATIC src/MeshOps.cpp src/StlImport.cpp)
target_link_libraries(meshbench_geometry PRIVATE Qt6::Core CGAL::CGAL ${MESHBENCH_GMSH_LIB})
target_include_directories(meshbench_geometry PRIVATE ${MESHBENCH_GMSH_INCLUDE})
if(OpenMP_CXX_FOUND)
  target_link_libraries(meshbench_geometry PRIVATE OpenMP::OpenMP_CXX)
endif()

set(MESHBENCH_SOURCES
  src/main.cpp
  src/Commands.cpp
  src/GmshCadSession.cpp
  src/MainWindow.cpp
  src/MainWindowCommands.cpp
  src/McpHttpServer.cpp
  src/McpProtocol.cpp
  src/MeshDocument.cpp
  src/LeakFix.cpp
  src/SceneExport.cpp
  src/Shrinkwrap.cpp
  src/StagePolyData.cpp
  src/VtkView.cpp
)

add_executable(meshbench ${MESHBENCH_SOURCES})
target_include_directories(meshbench PRIVATE src)
target_link_libraries(meshbench PRIVATE
  meshbench_geometry
  Qt6::Concurrent
  Qt6::Widgets
  Qt6::OpenGLWidgets
  Boost::headers
  ${VTK_LIBRARIES}
  CGAL::CGAL
  ${MESHBENCH_GMSH_LIB}
)
target_include_directories(meshbench PRIVATE ${MESHBENCH_GMSH_INCLUDE})
if(OpenMP_CXX_FOUND)
  target_link_libraries(meshbench PRIVATE OpenMP::OpenMP_CXX)
endif()

vtk_module_autoinit(
  TARGETS meshbench
  MODULES ${VTK_LIBRARIES}
)

if(MESHBENCH_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()
