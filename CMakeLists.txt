cmake_minimum_required(VERSION 3.16)
project(vision CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(Threads REQUIRED)

add_library(vision_core
    camera.cpp
    Uart.cpp
    image_process.cpp
)
target_include_directories(vision_core PUBLIC .)
target_compile_options(vision_core PRIVATE -Wall -Wextra)

add_executable(vision main.cpp)
target_link_libraries(vision PRIVATE vision_core Threads::Threads)
