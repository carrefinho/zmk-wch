if(CONFIG_ENTROPY_WCH_CH32V208_ADC)
  zephyr_library_named(zmk_wch_entropy)
  zephyr_library_sources(entropy_wch_adc.c)
endif()
