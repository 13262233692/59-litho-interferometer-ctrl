cmake_minimum_required(VERSION 3.20)
project(litho_interferometer_ctrl LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(ENABLE_HUGEPAGES "Enable huge page DMA buffer allocation" ON)
option(ENABLE_RT_SCHED "Enable SCHED_FIFO real-time scheduling" ON)

add_subdirectory(cpp)
