cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(gan_joint_can_test LANGUAGES C)

set(APP ${CMAKE_CURRENT_SOURCE_DIR}/../../app/src)
target_include_directories(app PRIVATE ${APP})
target_compile_definitions(app PRIVATE CAN_MODE_FOR_TEST=CAN_MODE_LOOPBACK
  CAN_REPLY_ID=0x00)   # in loopback the joint would take its own answer for a command
target_sources(app PRIVATE ${APP}/comms/can_mit.c src/test_can.c)
