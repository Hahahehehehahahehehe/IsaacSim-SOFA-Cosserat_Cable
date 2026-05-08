cmake_minimum_required(VERSION 3.22)

project(sofa_bridge_backend LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(MSVC)
    add_compile_options(/utf-8 /wd4819)
endif()

find_package(Sofa.Simulation.Graph REQUIRED)
find_package(Sofa.SimpleApi REQUIRED)
find_package(Sofa.Component REQUIRED)

add_library(sofa_bridge_backend SHARED
    src/sofa_bridge_backend.cpp
)

target_include_directories(sofa_bridge_backend
    PUBLIC
        "${CMAKE_CURRENT_SOURCE_DIR}/include"
)

target_link_libraries(sofa_bridge_backend
    PRIVATE
        Sofa.Simulation.Graph
        Sofa.SimpleApi
        Sofa.Component
)
