cmake_minimum_required(VERSION 3.16)
project(vision_opencv CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# 让 CMake 生成 build/compile_commands.json，编辑器就能知道真实的 -I 和 -D
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(Threads REQUIRED)
find_package(OpenCV REQUIRED)          # ← 和旧版唯一的构建差别

add_library(vision_core
    camera.cpp
    Uart.cpp
    image_process.cpp
)
target_include_directories(vision_core PUBLIC . ${OpenCV_INCLUDE_DIRS})
target_link_libraries(vision_core PUBLIC ${OpenCV_LIBS})
target_compile_options(vision_core PRIVATE -Wall -Wextra)

add_executable(vision main.cpp)
target_link_libraries(vision PRIVATE vision_core Threads::Threads)
target_compile_options(vision PRIVATE -Wall -Wextra)
