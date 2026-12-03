cmake_minimum_required(VERSION 3.28)
project(SelfDrivingSim LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# SFML is downloaded and built with the project, so there is nothing to install
set(BUILD_SHARED_LIBS OFF)
include(FetchContent)
FetchContent_Declare(SFML
    GIT_REPOSITORY https://github.com/SFML/SFML.git
    GIT_TAG 3.0.0
    GIT_SHALLOW ON
    EXCLUDE_FROM_ALL
    SYSTEM)
FetchContent_MakeAvailable(SFML)

add_executable(selfDriving src/selfDriving.cpp src/willow.h)
target_link_libraries(selfDriving PRIVATE SFML::Graphics)

# the program loads willow.json from its own folder
add_custom_command(TARGET selfDriving POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
        ${CMAKE_SOURCE_DIR}/data/willow.json
        $<TARGET_FILE_DIR:selfDriving>/willow.json)
