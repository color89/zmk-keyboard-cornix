/*
 * Cornix Battery & Wireless Mode Indicator LED (WS2812 x2 + MOSFET Power Gate)
 *
 * 1. Mode-Switch Indication (after automatic fallback or manual toggle):
 *    - 2.4GHz Dongle Mode : Cyan  (2x fast blink)
 *    - BLE / USB Mode     : Blue  (2x fast blink)
 *
 * 2. Cold Power-On Battery Level Indication:
 *    - 70%..100% : Green  (solid 1.2s)
 *    - 30%..69%  : Yellow (solid 1.2s)
 *    - 15%..29%  : Red    (solid 1.2s)
 *    -  1%..14%  : Red    (3x blink)
 *
 * 3. Runtime Low-Battery Warning:
 *    - Dropping to <= 20% or <= 10% : Red (3x blink)
 *
 * Cuts the WS2812 VCC MOSFET power rail (EXT_POWER pin) immediately after
 * the indication finishes so standby LED current is 0 uA.
 */

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/led_strip.h>
#include <zephyr/init.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include <zmk/battery.h>
#include <zmk/event_manager.h>
#include <zmk/events/battery_state_changed.h>

#if IS_ENABLED(CONFIG_CORNIX_24G_LINK)
#include <cornix_24g_link.h>
#endif

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

#define STRIP_NODE DT_NODELABEL(led_strip)
#define PWR_NODE   DT_NODELABEL(led_power)

#if DT_NODE_HAS_STATUS(STRIP_NODE, okay) && DT_NODE_EXISTS(PWR_NODE)

#define CHAIN_LEN            2
#define BOOT_CHECK_DELAY_MS  800
#define MODE_NOTICE_DELAY_MS 60
#define PWR_SETTLE_DELAY_MS  45
#define SOLID_HOLD_MS        1200
#define BLINK_ON_MS          200
#define BLINK_OFF_MS         160
#define RAIL_CUT_DELAY_MS    10

enum led_seq_stage {
    STAGE_IDLE = 0,
    STAGE_BOOT_BATTERY_WAIT,
    STAGE_PWR_SETTLE,
    STAGE_BLINK_OFF_1,
    STAGE_BLINK_ON_2,
    STAGE_BLINK_OFF_2,
    STAGE_BLINK_ON_3,
    STAGE_CLEAR_DATA,
    STAGE_CUT_POWER,
};

static const struct device *const strip_dev = DEVICE_DT_GET(STRIP_NODE);
static const struct gpio_dt_spec pwr_gpio = GPIO_DT_SPEC_GET(PWR_NODE, control_gpios);

static struct k_work_delayable led_seq_work;
static enum led_seq_stage current_stage = STAGE_IDLE;
static struct led_rgb active_color;
static uint8_t active_blink_count; /* 1 = solid hold, 2 = 2x blink, 3 = 3x blink */
static uint8_t boot_retries;
static int prev_soc = -1;

static void write_both_leds(struct led_rgb color) {
    struct led_rgb pixels[CHAIN_LEN] = { color, color };
    if (device_is_ready(strip_dev)) {
        (void)led_strip_update_rgb(strip_dev, pixels, CHAIN_LEN);
    }
}

static void select_pattern_for_soc(uint8_t soc, struct led_rgb *color, uint8_t *blinks) {
    if (soc >= 70) {
        *color = (struct led_rgb){ .r = 0, .g = 24, .b = 0 };
        *blinks = 1;
    } else if (soc >= 30) {
        *color = (struct led_rgb){ .r = 28, .g = 14, .b = 0 };
        *blinks = 1;
    } else if (soc >= 15) {
        *color = (struct led_rgb){ .r = 32, .g = 0, .b = 0 };
        *blinks = 1;
    } else {
        *color = (struct led_rgb){ .r = 32, .g = 0, .b = 0 };
        *blinks = 3;
    }
}

static void start_indicator_sequence(struct led_rgb color, uint8_t blink_count) {
    if (!gpio_is_ready_dt(&pwr_gpio) || !device_is_ready(strip_dev)) {
        return;
    }
    active_color = color;
    active_blink_count = blink_count;
    current_stage = STAGE_PWR_SETTLE;
    (void)gpio_pin_set_dt(&pwr_gpio, 1);
    k_work_reschedule(&led_seq_work, K_MSEC(PWR_SETTLE_DELAY_MS));
}

void cornix_led_indicate_mode(bool is_24g) {
    if (is_24g) {
        /* Cyan 2x blink = 2.4GHz Dongle Mode */
        start_indicator_sequence((struct led_rgb){ .r = 0, .g = 24, .b = 28 }, 2);
    } else {
        /* Blue 2x blink = BLE / USB Mode */
        start_indicator_sequence((struct led_rgb){ .r = 0, .g = 0, .b = 36 }, 2);
    }
}

static void led_seq_work_handler(struct k_work *work) {
    ARG_UNUSED(work);

    const struct led_rgb off_color = { .r = 0, .g = 0, .b = 0 };

    switch (current_stage) {
    case STAGE_BOOT_BATTERY_WAIT: {
        uint8_t soc = zmk_battery_state_of_charge();
        if (soc == 0 && boot_retries < 5) {
            boot_retries++;
            k_work_reschedule(&led_seq_work, K_MSEC(400));
            return;
        }
        prev_soc = (int)soc;
        struct led_rgb color;
        uint8_t blinks;
        select_pattern_for_soc(soc, &color, &blinks);
        start_indicator_sequence(color, blinks);
        break;
    }

    case STAGE_PWR_SETTLE:
        write_both_leds(active_color);
        if (active_blink_count >= 2) {
            current_stage = STAGE_BLINK_OFF_1;
            k_work_reschedule(&led_seq_work, K_MSEC(BLINK_ON_MS));
        } else {
            current_stage = STAGE_CLEAR_DATA;
            k_work_reschedule(&led_seq_work, K_MSEC(SOLID_HOLD_MS));
        }
        break;

    case STAGE_BLINK_OFF_1:
        write_both_leds(off_color);
        current_stage = STAGE_BLINK_ON_2;
        k_work_reschedule(&led_seq_work, K_MSEC(BLINK_OFF_MS));
        break;

    case STAGE_BLINK_ON_2:
        write_both_leds(active_color);
        if (active_blink_count >= 3) {
            current_stage = STAGE_BLINK_OFF_2;
        } else {
            current_stage = STAGE_CLEAR_DATA;
        }
        k_work_reschedule(&led_seq_work, K_MSEC(BLINK_ON_MS));
        break;

    case STAGE_BLINK_OFF_2:
        write_both_leds(off_color);
        current_stage = STAGE_BLINK_ON_3;
        k_work_reschedule(&led_seq_work, K_MSEC(BLINK_OFF_MS));
        break;

    case STAGE_BLINK_ON_3:
        write_both_leds(active_color);
        current_stage = STAGE_CLEAR_DATA;
        k_work_reschedule(&led_seq_work, K_MSEC(BLINK_ON_MS));
        break;

    case STAGE_CLEAR_DATA:
        write_both_leds(off_color);
        current_stage = STAGE_CUT_POWER;
        k_work_reschedule(&led_seq_work, K_MSEC(RAIL_CUT_DELAY_MS));
        break;

    case STAGE_CUT_POWER:
    case STAGE_IDLE:
    default:
        (void)gpio_pin_set_dt(&pwr_gpio, 0);
        current_stage = STAGE_IDLE;
        break;
    }
}

static int cornix_battery_led_listener(const zmk_event_t *eh) {
    const struct zmk_battery_state_changed *ev = as_zmk_battery_state_changed(eh);
    if (ev == NULL) {
        return ZMK_EV_EVENT_BUBBLE;
    }

    int soc = (int)ev->state_of_charge;
    if (prev_soc < 0) {
        prev_soc = soc;
        return ZMK_EV_EVENT_BUBBLE;
    }

    /* Warn with 3x red blink when crossing below 20% or 10% */
    if ((prev_soc > 20 && soc <= 20) || (prev_soc > 10 && soc <= 10)) {
        if (current_stage == STAGE_IDLE) {
            start_indicator_sequence((struct led_rgb){ .r = 32, .g = 0, .b = 0 }, 3);
        }
    }

    prev_soc = soc;
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(cornix_battery_led_ev, cornix_battery_led_listener);
ZMK_SUBSCRIPTION(cornix_battery_led_ev, zmk_battery_state_changed);

static int cornix_battery_led_init(void) {
    if (!gpio_is_ready_dt(&pwr_gpio)) {
        return -ENODEV;
    }
    /* Ensure WS2812 power rail starts OFF immediately at boot */
    (void)gpio_pin_configure_dt(&pwr_gpio, GPIO_OUTPUT_INACTIVE);

    k_work_init_delayable(&led_seq_work, led_seq_work_handler);

#if IS_ENABLED(CONFIG_CORNIX_24G_LINK)
    enum cornix_led_notice notice = cornix_24g_consume_boot_led_notice();
    if (notice == CORNIX_LED_NOTICE_24G) {
        cornix_led_indicate_mode(true);
        return 0;
    }
    if (notice == CORNIX_LED_NOTICE_BLE) {
        cornix_led_indicate_mode(false);
        return 0;
    }
    if (notice == CORNIX_LED_NOTICE_SILENT) {
        current_stage = STAGE_IDLE;
        return 0;
    }
#endif

    current_stage = STAGE_BOOT_BATTERY_WAIT;
    k_work_schedule(&led_seq_work, K_MSEC(BOOT_CHECK_DELAY_MS));
    return 0;
}

SYS_INIT(cornix_battery_led_init, APPLICATION, CONFIG_APPLICATION_INIT_PRIORITY);

#endif /* DT_NODE_HAS_STATUS(STRIP_NODE, okay) && DT_NODE_EXISTS(PWR_NODE) */
