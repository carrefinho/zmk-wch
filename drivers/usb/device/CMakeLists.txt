zephyr_library_named(zmk_wch_usb_dc)
zephyr_library_sources_ifdef(CONFIG_USB_DC_WCH usb_dc_wch.c)
zephyr_library_include_directories(${ZEPHYR_BASE}/drivers/usb/device)

# The interrupt handler must not hold up the radio's.
if(CONFIG_USB_DC_WCH AND CONFIG_SOC_FAMILY_CH5XX)
  zephyr_code_relocate(FILES ${CMAKE_CURRENT_LIST_DIR}/usb_dc_wch.c LOCATION RAM_TEXT NOKEEP)
endif()
