cmake_minimum_required(VERSION 3.10)
project(SmartTrafficControl LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(SFML_DIR "C:/SFML-3.1.0/lib/cmake/SFML")
find_package(SFML 3 COMPONENTS Graphics Window System REQUIRED)

add_executable(SmartTrafficControl
    src/main.cpp
    src/Vehicle.cpp
    src/Intersection.cpp
    src/Simulation.cpp
)

target_include_directories(SmartTrafficControl
    PRIVATE
        ${CMAKE_SOURCE_DIR}/include
)

target_link_libraries(SmartTrafficControl
    PRIVATE
        sfml-graphics
        sfml-window
        sfml-system
)

target_compile_options(SmartTrafficControl PRIVATE
    $<$<CXX_COMPILER_ID:MSVC>:/W4>
    $<$<NOT:$<CXX_COMPILER_ID:MSVC>>:-Wall -Wextra>
)
