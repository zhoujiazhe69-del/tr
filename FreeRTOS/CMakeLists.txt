add_library(freertos_kernel STATIC)

target_sources(freertos_kernel PRIVATE
    source/list.c
    source/queue.c
    source/tasks.c
    source/timers.c
    source/event_groups.c
    source/stream_buffer.c
    portable/MemMang/heap_4.c
    portable/GCC/${BOARD_FREERTOS_PORT}/port.c
)

target_include_directories(freertos_kernel PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/portable/GCC/${BOARD_FREERTOS_PORT}
    ${CODE_ROOT_DIR}/boards/${BOARD}/Config
)

target_link_libraries(freertos_kernel PUBLIC stm32cubemx)
