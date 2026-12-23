# Copyright (c) 2026 carrefinho
# SPDX-License-Identifier: Apache-2.0

zephyr_sources(soc.c soc_irq.S vector.S)
zephyr_sources_ifdef(CONFIG_PM power.c)
zephyr_sources_ifdef(CONFIG_REBOOT reboot.c)
zephyr_include_directories(.)

set(SOC_LINKER_SCRIPT ${ZEPHYR_BASE}/include/zephyr/arch/riscv/common/linker.ld CACHE INTERNAL "")

if(CONFIG_CH5XX_KERNEL_IN_RAM)
  # Not xip.c and init.c: they run before the copy, or do it.
  foreach(f sched.c timeout.c timer.c sem.c mutex.c queue.c work.c poll.c thread.c msg_q.c
            condvar.c events.c idle.c kheap.c mem_slab.c stack.c)
    zephyr_code_relocate(FILES ${ZEPHYR_BASE}/kernel/${f} LOCATION RAM_TEXT NOKEEP)
  endforeach()
  file(GLOB pm_c ${ZEPHYR_BASE}/subsys/pm/*.c ${ZEPHYR_BASE}/subsys/pm/policy/*.c)
  if(CONFIG_PM)
    zephyr_code_relocate(FILES ${pm_c} LOCATION RAM_TEXT NOKEEP)
  endif()
  file(GLOB arch_c ${ZEPHYR_BASE}/arch/riscv/core/*.S ${ZEPHYR_BASE}/arch/riscv/core/irq_manage.c)
  list(FILTER arch_c EXCLUDE REGEX "reset.S")
  zephyr_code_relocate(FILES ${arch_c} LOCATION RAM_TEXT NOKEEP)
  zephyr_code_relocate(FILES ${CMAKE_CURRENT_LIST_DIR}/../../../drivers/timer/wch_ch5xx_rtc_timer.c
                             ${CMAKE_CURRENT_LIST_DIR}/soc.c ${CMAKE_CURRENT_LIST_DIR}/power.c
                       LOCATION RAM_TEXT NOKEEP)
endif()
