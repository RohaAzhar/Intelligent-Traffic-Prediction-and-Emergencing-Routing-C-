cmake_minimum_required(VERSION 3.26)
project(TrafficSimulator)

set(CMAKE_CXX_STANDARD 17)

set(SFML_ROOT "${CMAKE_SOURCE_DIR}")
include_directories("${SFML_ROOT}/include")
link_directories("${SFML_ROOT}/lib")

add_executable(TrafficSimulator main.cpp DataStructures.h
        main.cpp
)

target_link_libraries(TrafficSimulator
        sfml-graphics
        sfml-window
        sfml-audio
        sfml-system)

# Copy all SFML DLLs from bin to cmake-build-debug
add_custom_command(TARGET TrafficSimulator POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_directory
        "${SFML_ROOT}/bin"
        "$<TARGET_FILE_DIR:TrafficSimulator>")

# Copy Arial.ttf to cmake-build-debug
add_custom_command(TARGET TrafficSimulator POST_BUILD
        COMMAND ${CMAKE_COMMAND} -E copy_if_different
        "${CMAKE_SOURCE_DIR}/Arial.ttf"
        "$<TARGET_FILE_DIR:TrafficSimulator>/Arial.ttf")