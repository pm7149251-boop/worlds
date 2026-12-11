cmake_minimum_required(VERSION 3.22.1)
project(realscale_terrain LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

add_library(realscale_terrain SHARED
    world_gen.cpp
    mesher.cpp
    chunk_manager.cpp
    renderer.cpp
)

target_compile_options(realscale_terrain PRIVATE -O3 -ffast-math -Wall)

find_library(log-lib log)
find_library(gles3-lib GLESv3)

target_link_libraries(realscale_terrain
    ${gles3-lib}
    ${log-lib}
)
