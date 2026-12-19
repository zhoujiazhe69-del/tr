# Select the board toolchain before CMake detects the compiler.
set(BOARD "h723" CACHE STRING "Target board")
list(APPEND CMAKE_TRY_COMPILE_PLATFORM_VARIABLES BOARD)
set(board_toolchain "${CMAKE_CURRENT_LIST_DIR}/../boards/${BOARD}/cmake/gcc-arm-none-eabi.cmake")
if(NOT BOARD MATCHES "^[a-z0-9_]+$" OR NOT EXISTS "${board_toolchain}")
    message(FATAL_ERROR "No toolchain for board '${BOARD}'. Available boards: h723, f407.")
endif()
include("${board_toolchain}")
