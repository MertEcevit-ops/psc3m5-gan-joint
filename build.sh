#!/usr/bin/env bash
# ./build.sh         firmware for the joint
# ./build.sh test    control and CAN tests, on the PC
# ./build.sh board   first test on a new board (see tests/board/src/test_board.c), builds only
set -euo pipefail
cd "$(dirname "$0")"; unset PYTHONPATH LD_LIBRARY_PATH
source "${ZEPHYR_VENV:-$HOME/zephyrproject/.venv}/bin/activate"
export ZEPHYR_BASE="${ZEPHYR_BASE:-$HOME/zephyrproject/zephyr}"
case "${1:-app}" in
  app)  west build -b gan_joint_psc3m5 app -d build/app ;;
  board) west build -b gan_joint_psc3m5 tests/board -d build/board ;;
  test) suites=(); for d in control can; do [ -d tests/$d ] && suites+=(-T tests/$d); done
        west twister "${suites[@]}" -p native_sim/native -O build/twister --inline-logs ;;
esac
