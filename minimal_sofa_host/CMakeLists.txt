cmake_minimum_required(VERSION 3.22)

project(minimal_sofa_host LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(MSVC)
    add_compile_options(/utf-8 /wd4819)
endif()

find_package(Sofa.Simulation.Graph REQUIRED)
find_package(Sofa.SimpleApi REQUIRED)
find_package(Sofa.Component REQUIRED)

add_executable(minimal_sofa_host src/main.cpp)

target_link_libraries(minimal_sofa_host
    PRIVATE
        Sofa.Simulation.Graph
        Sofa.SimpleApi
        Sofa.Component
)
