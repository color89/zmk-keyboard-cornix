/*
 * Cornix Dual-Mode 2.4GHz (1000Hz ShockBurst) + BLE/USB Fallback Link
 */

#pragma once

#include <stdbool.h>
#include <stdint.h>

enum cornix_link_mode {
    CORNIX_MODE_24G = 0,
    CORNIX_MODE_BLE_AUTO = 1,
    CORNIX_MODE_BLE_FORCED = 2,
};

enum cornix_led_notice {
    CORNIX_LED_NOTICE_NONE = 0,
    CORNIX_LED_NOTICE_24G = 1,
    CORNIX_LED_NOTICE_BLE = 2,
    CORNIX_LED_NOTICE_SILENT = 3,
};

bool cornix_24g_is_active(void);
enum cornix_link_mode cornix_24g_get_mode(void);
enum cornix_led_notice cornix_24g_consume_boot_led_notice(void);
void cornix_24g_request_mode_toggle(void);

/* Optional LED feedback hook implemented by cornix_battery_led.c */
void cornix_led_indicate_mode(bool is_24g);
