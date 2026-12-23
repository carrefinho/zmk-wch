# Copyright (c) 2026 carrefinho
# SPDX-License-Identifier: Apache-2.0

board_runner_args(minichlink "--dt-flash=y")
if(EXISTS ${ZEPHYR_BASE}/boards/common/minichlink.board.cmake)
  include(${ZEPHYR_BASE}/boards/common/minichlink.board.cmake)
endif()
