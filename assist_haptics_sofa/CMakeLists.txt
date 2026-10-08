cmake_minimum_required(VERSION 3.10)
project(assist_haptics_sofa)

set(CMAKE_CXX_STANDARD 20)

include_directories(src/)

file(GLOB_RECURSE HEADER_FILES
    "src/*.h"
    "src/*.inl"
)

file(GLOB_RECURSE SOURCE_FILES
    "src/*.cpp"
)

find_package(assist_core REQUIRED)
find_package(assist_sofa REQUIRED)
find_package(assist_haptics REQUIRED)
find_package(assist_simuFactory REQUIRED)

add_library(${PROJECT_NAME} SHARED ${SOURCE_FILES} ${HEADER_FILES})
target_link_libraries(${PROJECT_NAME} assist_core assist_sofa assist_haptics assist_simuFactory)

assist_create_plugin(${PROJECT_NAME}
    description [[SOFA bindings for Assist haptic interfaces]]
    persistence [[silent]]
    auto-load [[
assist_haptics
assist_sofa
]])
