# The reference board has a 10-pin debug connector and needs an external J-Link.
board_runner_args(jlink "--device=PSC3M5xDS2xxQ1" "--speed=4000")
include(${ZEPHYR_BASE}/boards/common/jlink.board.cmake)
