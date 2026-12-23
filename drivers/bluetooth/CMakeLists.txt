if(CONFIG_BT_WCH_NIMBLE)
  if(NOT EXISTS "${NIMBLE_DIR}/nimble/controller")
    message(FATAL_ERROR "Set NIMBLE_DIR to an Apache NimBLE checkout")
  endif()
  set(N ${NIMBLE_DIR})

  if(CONFIG_SOC_CH585)
    set(radio radio_ch585)
    set(chip_sources cputime_ch585.c fastmem.c earlymem.c)
  else()
    set(radio radio)
    set(chip_sources cputime_v208.c)
  endif()

  zephyr_library_named(zmk_wch_bluetooth)
  zephyr_library_include_directories(
    .
    config
    npl
    ${radio}
    ${N}/porting/nimble/include
    ${N}/nimble/include
    ${N}/nimble/controller/include
    ${N}/nimble/transport/include
  )
  # Not built: isochronous channels, channel sounding, direct test mode.
  file(GLOB ll_sources ${N}/nimble/controller/src/*.c)
  list(FILTER ll_sources EXCLUDE REGEX "_(crypto|cs|cs_drbg|iso|iso_big|isoal|dtm)\\.c$")
  zephyr_library_sources(
    hci_nimble.c
    npl_zephyr.c
    ${chip_sources}
    ${radio}/ble_phy.c
    ${radio}/ble_hw.c
    ${ll_sources}
    ${N}/nimble/transport/src/transport.c
    ${N}/porting/nimble/src/os_cputime.c
    ${N}/porting/nimble/src/os_mbuf.c
    ${N}/porting/nimble/src/os_mempool.c
    ${N}/porting/nimble/src/os_msys.c
    ${N}/porting/nimble/src/mem.c
    ${N}/porting/nimble/src/endian.c
  )
  if(CONFIG_SOC_CH585)
    # Flash is slow, and all of this runs between two packets.
    set(L ${N}/nimble/controller/src)
    zephyr_code_relocate(FILES
      ${CMAKE_CURRENT_LIST_DIR}/hci_nimble.c
      ${CMAKE_CURRENT_LIST_DIR}/npl_zephyr.c
      ${CMAKE_CURRENT_LIST_DIR}/cputime_ch585.c
      ${CMAKE_CURRENT_LIST_DIR}/fastmem.c
      ${CMAKE_CURRENT_LIST_DIR}/radio_ch585/ble_hw.c
      ${L}/ble_ll.c ${L}/ble_ll_adv.c ${L}/ble_ll_conn.c ${L}/ble_ll_pdu.c ${L}/ble_ll_rand.c
      ${L}/ble_ll_resolv.c ${L}/ble_ll_rfmgmt.c ${L}/ble_ll_scan.c ${L}/ble_ll_sched.c
      ${L}/ble_ll_utils.c ${L}/ble_ll_whitelist.c
      ${N}/porting/nimble/src/os_cputime.c ${N}/porting/nimble/src/os_mbuf.c
      ${N}/porting/nimble/src/os_mempool.c ${N}/porting/nimble/src/endian.c
      LOCATION RAM_TEXT NOKEEP)
    # Making the key for pairing: 8 s of CPU time at every start from flash.
    set(p256 ${ZEPHYR_MBEDTLS_MODULE_DIR}/3rdparty/p256-m/p256-m/p256-m.c)
    if(CONFIG_BT_SMP AND EXISTS ${p256})
      zephyr_code_relocate(FILES ${p256} LOCATION RAM_TEXT NOKEEP)
    endif()
    set_source_files_properties(fastmem.c earlymem.c PROPERTIES COMPILE_OPTIONS
      "-O2;-ffreestanding;-fno-tree-loop-distribute-patterns")
    zephyr_linker_sources(RWDATA ramfunc_ch585.ld)
  else()
    zephyr_linker_sources(RWDATA ramfunc.ld)
    zephyr_linker_sources(ROM_START SORT_KEY zz_fast fastflash.ld)
  endif()
endif()
