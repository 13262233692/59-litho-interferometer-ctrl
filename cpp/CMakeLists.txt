cmake_minimum_required(VERSION 3.20)

set(INTERFEROMETER_SOURCES
    src/pcie_dma/dma_buffer.cpp
    src/pcie_dma/dma_controller.cpp
    src/pcie_dma/interrupt_poller.cpp
    src/decoder/phase_stream_decoder.cpp
    src/decoder/fringe_counter.cpp
    src/decoder/interferometer_protocol.cpp
    src/ring_buffer/spsc_ring_buffer.cpp
    src/main.cpp
)

add_executable(interferometer_capture ${INTERFEROMETER_SOURCES})

target_include_directories(interferometer_capture PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/../bridge
)

if(ENABLE_HUGEPAGES)
    target_compile_definitions(interferometer_capture PRIVATE USE_HUGEPAGES=1)
endif()

if(ENABLE_RT_SCHED)
    target_compile_definitions(interferometer_capture PRIVATE USE_RT_SCHED=1)
endif()

target_compile_options(interferometer_capture PRIVATE
    -O3 -march=native -flto -fno-exceptions -fno-rtti
    -Wall -Wextra -Wpedantic
)

target_link_libraries(interferometer_capture PRIVATE
    rt pthread
)
