# Python wrapper around open-spite's DynamicRoadmapTool, used unmodified.
# Built in the Dockerfile: OPEN_SPITE_DIR points at a clone of parasollab/open-spite.
cmake_minimum_required(VERSION 3.20)
project(spite_core LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(pybind11 CONFIG REQUIRED)
add_subdirectory(${OPEN_SPITE_DIR} open_spite EXCLUDE_FROM_ALL)

pybind11_add_module(spite_core bindings.cpp)
target_link_libraries(spite_core PRIVATE open_spite)
install(TARGETS spite_core open_spite_gdiam LIBRARY DESTINATION .)
set_target_properties(spite_core PROPERTIES INSTALL_RPATH "$ORIGIN")
