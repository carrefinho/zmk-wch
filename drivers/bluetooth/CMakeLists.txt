if(CONFIG_BT_V208_NIMBLE)
  if(NOT EXISTS "${V208_NIMBLE_DIR}/nimble/controller")
    message(FATAL_ERROR "Set V208_NIMBLE_DIR to an Apache NimBLE checkout")
  endif()
  set(N ${V208_NIMBLE_DIR})

  zephyr_library_named(zmk_wch_bluetooth)
  zephyr_library_include_directories(
    .
    config
    npl
    radio
    ${N}/porting/nimble/include
    ${N}/nimble/include
    ${N}/nimble/controller/include
    ${N}/nimble/transport/include
  )
  # Not built: isochronous channels, channel sounding, direct test mode.
  file(GLOB ll_sources ${N}/nimble/controller/src/*.c)
  list(FILTER ll_sources EXCLUDE REGEX "_(crypto|cs|cs_drbg|iso|iso_big|isoal|dtm)\\.c$")
  zephyr_library_sources(
    hci_nimble_v208.c
    npl_zephyr.c
    cputime_v208.c
    radio/ble_phy.c
    radio/ble_hw.c
    ${ll_sources}
    ${N}/nimble/transport/src/transport.c
    ${N}/porting/nimble/src/os_cputime.c
    ${N}/porting/nimble/src/os_mbuf.c
    ${N}/porting/nimble/src/os_mempool.c
    ${N}/porting/nimble/src/os_msys.c
    ${N}/porting/nimble/src/mem.c
    ${N}/porting/nimble/src/endian.c
  )
  zephyr_linker_sources(RWDATA ramfunc.ld)
  zephyr_linker_sources(ROM_START SORT_KEY zz_fast fastflash.ld)
endif()
