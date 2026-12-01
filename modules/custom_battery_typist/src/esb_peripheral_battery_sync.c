/*
 * Stateless ESB Peripheral Battery Sync
 *
 * Unlike BLE GATT, ESB is stateless and the USB dongle cannot actively poll
 * sleeping peripherals when plugged in. ZMK's built-in battery.c also only
 * emits zmk_battery_state_changed when the percentage changes by >= 1%.
 *
 * To keep zero idle standby power while ensuring the dongle always has fresh
 * battery data, this helper re-emits the current battery state:
 *   1. Once 2 seconds after peripheral boot (after SAADC & ESB are ready).
 *   2. Piggybacked 10 ms after a keypress, throttled to once every 30 seconds
 *      (zero timers or radio activity while idle).
 */

#include <zephyr/init.h>
#include <zephyr/kernel.h>

#include <zmk/battery.h>
#include <zmk/event_manager.h>
#include <zmk/events/battery_state_changed.h>
#include <zmk/events/position_state_changed.h>

#define BATTERY_SYNC_THROTTLE_MS 30000
#define BATTERY_SYNC_KEY_DELAY_MS 10
#define BATTERY_SYNC_BOOT_DELAY_MS 2000

static int64_t last_sync_uptime_ms = 0;
static struct k_work_delayable battery_sync_work;

static void battery_sync_work_handler(struct k_work *work) {
    ARG_UNUSED(work);

    uint8_t soc = zmk_battery_state_of_charge();
    if (soc > 0) {
        raise_zmk_battery_state_changed((struct zmk_battery_state_changed){
            .state_of_charge = soc,
        });
    } else {
        /* ADC sample not ready yet; allow retry on next keypress */
        last_sync_uptime_ms = 0;
    }
}

static int esb_bat_sync_pos_listener(const zmk_event_t *eh) {
    const struct zmk_position_state_changed *ev = as_zmk_position_state_changed(eh);
    if (ev == NULL || !ev->state) {
        return ZMK_EV_EVENT_BUBBLE;
    }

    int64_t now = k_uptime_get();
    if (last_sync_uptime_ms == 0 || (now - last_sync_uptime_ms) >= BATTERY_SYNC_THROTTLE_MS) {
        last_sync_uptime_ms = now;
        k_work_reschedule(&battery_sync_work, K_MSEC(BATTERY_SYNC_KEY_DELAY_MS));
    }

    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(esb_peripheral_battery_sync_listener, esb_bat_sync_pos_listener);
ZMK_SUBSCRIPTION(esb_peripheral_battery_sync_listener, zmk_position_state_changed);

static int esb_peripheral_battery_sync_init(void) {
    k_work_init_delayable(&battery_sync_work, battery_sync_work_handler);
    k_work_schedule(&battery_sync_work, K_MSEC(BATTERY_SYNC_BOOT_DELAY_MS));
    return 0;
}

SYS_INIT(esb_peripheral_battery_sync_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);
