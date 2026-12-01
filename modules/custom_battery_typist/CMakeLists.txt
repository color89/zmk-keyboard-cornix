if(CONFIG_CUSTOM_BATTERY_TYPIST OR CONFIG_CUSTOM_ESB_PERIPHERAL_BATTERY_SYNC OR CONFIG_CUSTOM_CORNIX_BATTERY_LED)
  zephyr_library_named(custom_battery_typist)
  zephyr_library_include_directories(${APPLICATION_SOURCE_DIR}/include)

  if(CONFIG_CUSTOM_BATTERY_TYPIST)
    zephyr_library_sources(src/behavior_battery_type.c)
  endif()

  if(CONFIG_CUSTOM_ESB_PERIPHERAL_BATTERY_SYNC)
    zephyr_library_sources(src/esb_peripheral_battery_sync.c)
  endif()

  if(CONFIG_CUSTOM_CORNIX_BATTERY_LED)
    zephyr_library_sources(src/cornix_battery_led.c)
  endif()
endif()
