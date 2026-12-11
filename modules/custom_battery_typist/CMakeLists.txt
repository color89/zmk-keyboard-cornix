if(CONFIG_CUSTOM_BATTERY_TYPIST
   OR CONFIG_CUSTOM_ESB_PERIPHERAL_BATTERY_SYNC
   OR CONFIG_CUSTOM_CORNIX_BATTERY_LED
   OR CONFIG_CORNIX_24G_LINK)
  target_include_directories(app PRIVATE
    ${APPLICATION_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )

  if(CONFIG_CORNIX_24G_LINK)
    # Prepend cornix_24g_link.c ahead of all west.yml module sources (such as
    # runtime-combo, input-stream, kscan-diagnostics) and core ZMK sources so
    # 2.4GHz mode always intercepts matrix & sensor events first.
    get_target_property(_cornix_existing_app_srcs app SOURCES)
    if(NOT _cornix_existing_app_srcs)
      set(_cornix_existing_app_srcs "")
    endif()
    set_property(TARGET app PROPERTY SOURCES
      "${CMAKE_CURRENT_SOURCE_DIR}/src/cornix_24g_link.c"
      ${_cornix_existing_app_srcs}
    )

    if(CONFIG_BT AND NOT CONFIG_CORNIX_24G_ROLE_DONGLE)
      if(CONFIG_BT_BROADCASTER)
        zephyr_ld_options(-Wl,--wrap=bt_le_adv_start)
        if(CONFIG_BT_EXT_ADV)
          zephyr_ld_options(-Wl,--wrap=bt_le_ext_adv_start)
        endif()
      endif()
      if(CONFIG_BT_OBSERVER)
        zephyr_ld_options(-Wl,--wrap=bt_le_scan_start)
      endif()
    endif()

    if(CONFIG_CUSTOM_CORNIX_MODE_BEHAVIOR)
      target_sources(app PRIVATE src/behavior_cornix_mode.c)
    endif()
  endif()

  if(CONFIG_CUSTOM_BATTERY_TYPIST)
    target_sources(app PRIVATE src/behavior_battery_type.c)
  endif()

  if(CONFIG_CUSTOM_ESB_PERIPHERAL_BATTERY_SYNC)
    target_sources(app PRIVATE src/esb_peripheral_battery_sync.c)
  endif()

  if(CONFIG_CUSTOM_CORNIX_BATTERY_LED)
    target_sources(app PRIVATE src/cornix_battery_led.c)
  endif()
endif()
