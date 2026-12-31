cmake_minimum_required(VERSION 3.20.0)
list(APPEND BOARD_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../..)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(gan_joint_board_test LANGUAGES C)

set(APP ${CMAKE_CURRENT_SOURCE_DIR}/../../app/src)
target_include_directories(app PRIVATE ${APP})
target_compile_options(app PRIVATE -Ofast)
target_sources(app PRIVATE ${APP}/hw/hw.c ${APP}/hw/calibration_store.c ${APP}/fast_loop.c src/test_board.c)
