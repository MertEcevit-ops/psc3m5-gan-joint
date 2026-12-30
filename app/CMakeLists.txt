cmake_minimum_required(VERSION 3.20.0)
list(APPEND BOARD_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)   # our own board lives next to the app
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(gan_joint LANGUAGES C)

target_include_directories(app PRIVATE src)
target_compile_options(app PRIVATE -Ofast -Wall -Wdouble-promotion)
target_sources(app PRIVATE            # in the order they come into play
  src/main.c
  src/hw/hw.c
  src/hw/calibration_store.c
  src/fast_loop.c
  src/comms/can_mit.c
  src/comms/shell.c
)
