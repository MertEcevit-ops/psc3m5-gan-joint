cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(gan_joint_control_test LANGUAGES C)

set(APP ${CMAKE_CURRENT_SOURCE_DIR}/../../app/src)
target_include_directories(app PRIVATE src ${APP})
# sim_hw.h takes the place of hw/hw.h: the control code itself is the one that runs on the chip
target_compile_options(app PRIVATE -include ${CMAKE_CURRENT_SOURCE_DIR}/src/sim_hw.h)
target_sources(app PRIVATE ${APP}/fast_loop.c src/sim_motor.c src/test_control.c)
