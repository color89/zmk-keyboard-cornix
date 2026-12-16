/*
 * Battery Level Typing Behavior for ZMK
 *
 * Sends battery levels as keystrokes: "Batt -> A50% B80% ESB" (or BT0 / USB)
 * Assumes US keyboard layout on the host OS.
 *
 * Uses a non-blocking k_work_delayable state machine (1 HID report per tick)
 * so k_sys_work_q is never blocked and BLE HOG report queues never overflow.
 */

#define DT_DRV_COMPAT zmk_behavior_battery_type

#include <stdio.h>
#include <string.h>
#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <drivers/behavior.h>
#include <zmk/behavior.h>
#include <zmk/battery.h>
#include <zmk/endpoints.h>
#include <zmk/event_manager.h>
#include <zmk/events/battery_state_changed.h>
#include <zmk/events/keycode_state_changed.h>
#include <zmk/keymap.h>

#if IS_ENABLED(CONFIG_ZMK_BLE)
#include <zmk/ble.h>
#endif

#if IS_ENABLED(CONFIG_ZMK_SPLIT_BLE_CENTRAL_BATTERY_LEVEL_FETCHING)
#include <zmk/split/central.h>
#endif

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

/* ----------------------------------------------------------------
 * Non-blocking keystroke state machine timing (ms)
 * ---------------------------------------------------------------- */
#define INITIAL_SYNC_WAIT_MS      35
#define KEYSTROKE_STEP_USB_MS     10
#define KEYSTROKE_STEP_BLE_MS     20

/* ----------------------------------------------------------------
 * Output format definition
 * ---------------------------------------------------------------- */
#define FORMAT_PREFIX   "Batt -> A"
#define FORMAT_MIDDLE   "% B"
#define FORMAT_SUFFIX   "%"
#define FORMAT_NO_DATA  "--"

/* ----------------------------------------------------------------
 * US layout keycode mapping
 * ---------------------------------------------------------------- */
struct char_keycode {
    uint32_t keycode;
    bool shift;
};

/* HID Usage IDs (USB HID Usage Tables, Keyboard/Keypad Page 0x07) */
#define HID_KEY_A          0x04
#define HID_KEY_B          0x05
#define HID_KEY_C          0x06
#define HID_KEY_D          0x07
#define HID_KEY_E          0x08
#define HID_KEY_F          0x09
#define HID_KEY_G          0x0A
#define HID_KEY_H          0x0B
#define HID_KEY_I          0x0C
#define HID_KEY_J          0x0D
#define HID_KEY_K          0x0E
#define HID_KEY_L          0x0F
#define HID_KEY_M          0x10
#define HID_KEY_N          0x11
#define HID_KEY_O          0x12
#define HID_KEY_P          0x13
#define HID_KEY_Q          0x14
#define HID_KEY_R          0x15
#define HID_KEY_S          0x16
#define HID_KEY_T          0x17
#define HID_KEY_U          0x18
#define HID_KEY_V          0x19
#define HID_KEY_W          0x1A
#define HID_KEY_X          0x1B
#define HID_KEY_Y          0x1C
#define HID_KEY_Z          0x1D
#define HID_KEY_1          0x1E
#define HID_KEY_2          0x1F
#define HID_KEY_3          0x20
#define HID_KEY_4          0x21
#define HID_KEY_5          0x22
#define HID_KEY_6          0x23
#define HID_KEY_7          0x24
#define HID_KEY_8          0x25
#define HID_KEY_9          0x26
#define HID_KEY_0          0x27
#define HID_KEY_SPACE      0x2C
#define HID_KEY_MINUS      0x2D
#define HID_KEY_SEMICOLON  0x33
#define HID_KEY_PERIOD     0x37
#define HID_KEY_LSHIFT     0xE1

static const struct char_keycode CHAR_MAP[] = {
    ['0'] = { .keycode = HID_KEY_0, .shift = false },
    ['1'] = { .keycode = HID_KEY_1, .shift = false },
    ['2'] = { .keycode = HID_KEY_2, .shift = false },
    ['3'] = { .keycode = HID_KEY_3, .shift = false },
    ['4'] = { .keycode = HID_KEY_4, .shift = false },
    ['5'] = { .keycode = HID_KEY_5, .shift = false },
    ['6'] = { .keycode = HID_KEY_6, .shift = false },
    ['7'] = { .keycode = HID_KEY_7, .shift = false },
    ['8'] = { .keycode = HID_KEY_8, .shift = false },
    ['9'] = { .keycode = HID_KEY_9, .shift = false },
    ['A'] = { .keycode = HID_KEY_A, .shift = true },
    ['B'] = { .keycode = HID_KEY_B, .shift = true },
    ['C'] = { .keycode = HID_KEY_C, .shift = true },
    ['D'] = { .keycode = HID_KEY_D, .shift = true },
    ['E'] = { .keycode = HID_KEY_E, .shift = true },
    ['F'] = { .keycode = HID_KEY_F, .shift = true },
    ['G'] = { .keycode = HID_KEY_G, .shift = true },
    ['H'] = { .keycode = HID_KEY_H, .shift = true },
    ['I'] = { .keycode = HID_KEY_I, .shift = true },
    ['J'] = { .keycode = HID_KEY_J, .shift = true },
    ['K'] = { .keycode = HID_KEY_K, .shift = true },
    ['L'] = { .keycode = HID_KEY_L, .shift = true },
    ['M'] = { .keycode = HID_KEY_M, .shift = true },
    ['N'] = { .keycode = HID_KEY_N, .shift = true },
    ['O'] = { .keycode = HID_KEY_O, .shift = true },
    ['P'] = { .keycode = HID_KEY_P, .shift = true },
    ['Q'] = { .keycode = HID_KEY_Q, .shift = true },
    ['R'] = { .keycode = HID_KEY_R, .shift = true },
    ['S'] = { .keycode = HID_KEY_S, .shift = true },
    ['T'] = { .keycode = HID_KEY_T, .shift = true },
    ['U'] = { .keycode = HID_KEY_U, .shift = true },
    ['V'] = { .keycode = HID_KEY_V, .shift = true },
    ['W'] = { .keycode = HID_KEY_W, .shift = true },
    ['X'] = { .keycode = HID_KEY_X, .shift = true },
    ['Y'] = { .keycode = HID_KEY_Y, .shift = true },
    ['Z'] = { .keycode = HID_KEY_Z, .shift = true },
    ['a'] = { .keycode = HID_KEY_A, .shift = false },
    ['b'] = { .keycode = HID_KEY_B, .shift = false },
    ['c'] = { .keycode = HID_KEY_C, .shift = false },
    ['d'] = { .keycode = HID_KEY_D, .shift = false },
    ['e'] = { .keycode = HID_KEY_E, .shift = false },
    ['f'] = { .keycode = HID_KEY_F, .shift = false },
    ['g'] = { .keycode = HID_KEY_G, .shift = false },
    ['h'] = { .keycode = HID_KEY_H, .shift = false },
    ['i'] = { .keycode = HID_KEY_I, .shift = false },
    ['j'] = { .keycode = HID_KEY_J, .shift = false },
    ['k'] = { .keycode = HID_KEY_K, .shift = false },
    ['l'] = { .keycode = HID_KEY_L, .shift = false },
    ['m'] = { .keycode = HID_KEY_M, .shift = false },
    ['n'] = { .keycode = HID_KEY_N, .shift = false },
    ['o'] = { .keycode = HID_KEY_O, .shift = false },
    ['p'] = { .keycode = HID_KEY_P, .shift = false },
    ['q'] = { .keycode = HID_KEY_Q, .shift = false },
    ['r'] = { .keycode = HID_KEY_R, .shift = false },
    ['s'] = { .keycode = HID_KEY_S, .shift = false },
    ['t'] = { .keycode = HID_KEY_T, .shift = false },
    ['u'] = { .keycode = HID_KEY_U, .shift = false },
    ['v'] = { .keycode = HID_KEY_V, .shift = false },
    ['w'] = { .keycode = HID_KEY_W, .shift = false },
    ['x'] = { .keycode = HID_KEY_X, .shift = false },
    ['y'] = { .keycode = HID_KEY_Y, .shift = false },
    ['z'] = { .keycode = HID_KEY_Z, .shift = false },
    [' '] = { .keycode = HID_KEY_SPACE, .shift = false },
    [':'] = { .keycode = HID_KEY_SEMICOLON, .shift = true },   /* US: Shift+; = : */
    ['%'] = { .keycode = HID_KEY_5, .shift = true },            /* US: Shift+5 = % */
    ['-'] = { .keycode = HID_KEY_MINUS, .shift = false },
    ['>'] = { .keycode = HID_KEY_PERIOD, .shift = true },       /* US: Shift+. = > */
};

#define CHAR_MAP_SIZE (sizeof(CHAR_MAP) / sizeof(CHAR_MAP[0]))

/* ----------------------------------------------------------------
 * Battery level retrieval (supports both 2.4GHz Dongle & BLE Split)
 * ---------------------------------------------------------------- */

static int cached_peripheral_bat[4] = { -1, -1, -1, -1 };

#if IS_ENABLED(CONFIG_ZMK_BATTERY_REPORTING)
static int peripheral_battery_listener(const zmk_event_t *eh) {
    const struct zmk_peripheral_battery_state_changed *ev =
        as_zmk_peripheral_battery_state_changed(eh);
    if (ev != NULL && ev->source < ARRAY_SIZE(cached_peripheral_bat)) {
        cached_peripheral_bat[ev->source] = (int)ev->state_of_charge;
    }
    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(behavior_battery_type_listener, peripheral_battery_listener);
ZMK_SUBSCRIPTION(behavior_battery_type_listener, zmk_peripheral_battery_state_changed);
#endif

static int get_peripheral_slot_battery(uint8_t slot) {
#if IS_ENABLED(CONFIG_ZMK_SPLIT_BLE_CENTRAL_BATTERY_LEVEL_FETCHING) && \
    !IS_ENABLED(CONFIG_CORNIX_24G_ROLE_DONGLE)
    uint8_t level = 0;
    int rc = zmk_split_central_get_peripheral_battery_level(slot, &level);
    if (rc == 0 && level > 0) {
        return (int)level;
    }
    if (rc == -ENOTCONN) {
        return -1;
    }
#endif
    if (slot < ARRAY_SIZE(cached_peripheral_bat) && cached_peripheral_bat[slot] > 0) {
        return cached_peripheral_bat[slot];
    }
    return -1;
}

static int get_0_battery(void) {
#if IS_ENABLED(CONFIG_BOARD_CORNIX_LEFT) && IS_ENABLED(CONFIG_ZMK_BATTERY_REPORTING)
    uint8_t soc = zmk_battery_state_of_charge();
    return (soc > 0U) ? (int)soc : -1;
#else
    return get_peripheral_slot_battery(0);
#endif
}

static int get_1_battery(void) {
#if IS_ENABLED(CONFIG_BOARD_CORNIX_LEFT)
    return get_peripheral_slot_battery(0);
#else
    return get_peripheral_slot_battery(1);
#endif
}

/* ----------------------------------------------------------------
 * Non-blocking keystroke state machine
 * ---------------------------------------------------------------- */

enum typing_step_phase {
    TYPING_PHASE_START = 0,
    TYPING_PHASE_KEY_DOWN = 1,
    TYPING_PHASE_KEY_UP = 2,
    TYPING_PHASE_SHIFT_UP = 3,
};

static struct k_work_delayable battery_type_work;
static char typing_buf[40];
static size_t typing_idx;
static enum typing_step_phase typing_phase;
static uint32_t typing_step_ms = KEYSTROKE_STEP_USB_MS;
static bool typing_active;

static void build_battery_string(void) {
    int left_bat = get_0_battery();
    int right_bat = get_1_battery();

    char left_str[8];
    char right_str[8];
    const char *mode_suffix = "";

    if (left_bat >= 0) {
        snprintf(left_str, sizeof(left_str), "%d", left_bat);
    } else {
        snprintf(left_str, sizeof(left_str), "%s", FORMAT_NO_DATA);
    }

    if (right_bat >= 0) {
        snprintf(right_str, sizeof(right_str), "%d", right_bat);
    } else {
        snprintf(right_str, sizeof(right_str), "%s", FORMAT_NO_DATA);
    }

#if IS_ENABLED(CONFIG_CORNIX_24G_ROLE_DONGLE) || IS_ENABLED(CONFIG_ZMK_SPLIT_ESB)
    mode_suffix = " ESB";
    typing_step_ms = KEYSTROKE_STEP_USB_MS;
#elif IS_ENABLED(CONFIG_ZMK_BLE)
    struct zmk_endpoint_instance ep = zmk_endpoint_get_selected();
    static char bt_suffix[8];
    if (ep.transport == ZMK_TRANSPORT_USB) {
        mode_suffix = " USB";
        typing_step_ms = KEYSTROKE_STEP_USB_MS;
    } else {
        int active = zmk_ble_active_profile_index();
        if (active >= 0 && active <= 9) {
            snprintf(bt_suffix, sizeof(bt_suffix), " BT%d", active);
            mode_suffix = bt_suffix;
        } else {
            mode_suffix = " " FORMAT_NO_DATA;
        }
        typing_step_ms = KEYSTROKE_STEP_BLE_MS;
    }
#else
    mode_suffix = " USB";
    typing_step_ms = KEYSTROKE_STEP_USB_MS;
#endif

    snprintf(typing_buf, sizeof(typing_buf), "%s%s%s%s%s%s",
             FORMAT_PREFIX, left_str, FORMAT_MIDDLE, right_str, FORMAT_SUFFIX, mode_suffix);
}

static void battery_type_work_handler(struct k_work *work) {
    ARG_UNUSED(work);

    while (typing_buf[typing_idx] != '\0') {
        uint8_t ch = (uint8_t)typing_buf[typing_idx];
        if (ch >= CHAR_MAP_SIZE || CHAR_MAP[ch].keycode == 0) {
            LOG_WRN("No keycode mapping for char: 0x%02x", ch);
            typing_idx++;
            typing_phase = TYPING_PHASE_START;
            continue;
        }

        const struct char_keycode *mapping = &CHAR_MAP[ch];

        switch (typing_phase) {
        case TYPING_PHASE_START:
            if (mapping->shift) {
                raise_zmk_keycode_state_changed_from_encoded(HID_KEY_LSHIFT, true, k_uptime_get());
                typing_phase = TYPING_PHASE_KEY_DOWN;
                k_work_schedule(&battery_type_work, K_MSEC(typing_step_ms));
                return;
            }
            /* Unshifted character: press key immediately in this tick */
            raise_zmk_keycode_state_changed_from_encoded(mapping->keycode, true, k_uptime_get());
            typing_phase = TYPING_PHASE_KEY_UP;
            k_work_schedule(&battery_type_work, K_MSEC(typing_step_ms));
            return;

        case TYPING_PHASE_KEY_DOWN:
            raise_zmk_keycode_state_changed_from_encoded(mapping->keycode, true, k_uptime_get());
            typing_phase = TYPING_PHASE_KEY_UP;
            k_work_schedule(&battery_type_work, K_MSEC(typing_step_ms));
            return;

        case TYPING_PHASE_KEY_UP:
            raise_zmk_keycode_state_changed_from_encoded(mapping->keycode, false, k_uptime_get());
            if (mapping->shift) {
                typing_phase = TYPING_PHASE_SHIFT_UP;
            } else {
                typing_idx++;
                typing_phase = TYPING_PHASE_START;
            }
            k_work_schedule(&battery_type_work, K_MSEC(typing_step_ms));
            return;

        case TYPING_PHASE_SHIFT_UP:
            raise_zmk_keycode_state_changed_from_encoded(HID_KEY_LSHIFT, false, k_uptime_get());
            typing_idx++;
            typing_phase = TYPING_PHASE_START;
            k_work_schedule(&battery_type_work, K_MSEC(typing_step_ms));
            return;
        }
    }

    typing_active = false;
}

static int on_keymap_binding_pressed(struct zmk_behavior_binding *binding,
                                     struct zmk_behavior_binding_event event) {
    ARG_UNUSED(binding);
    ARG_UNUSED(event);

    if (!typing_active && !k_work_delayable_is_pending(&battery_type_work)) {
        build_battery_string();
        typing_idx = 0;
        typing_phase = TYPING_PHASE_START;
        typing_active = true;
        k_work_schedule(&battery_type_work, K_MSEC(INITIAL_SYNC_WAIT_MS));
    }

    return ZMK_BEHAVIOR_OPAQUE;
}

static int on_keymap_binding_released(struct zmk_behavior_binding *binding,
                                      struct zmk_behavior_binding_event event) {
    ARG_UNUSED(binding);
    ARG_UNUSED(event);
    return ZMK_BEHAVIOR_OPAQUE;
}

static int behavior_battery_type_init(const struct device *dev) {
    ARG_UNUSED(dev);
    k_work_init_delayable(&battery_type_work, battery_type_work_handler);
    return 0;
}

static const struct behavior_driver_api behavior_battery_type_driver_api = {
    .binding_pressed = on_keymap_binding_pressed,
    .binding_released = on_keymap_binding_released,
#if IS_ENABLED(CONFIG_ZMK_BEHAVIOR_METADATA)
    .get_parameter_metadata = zmk_behavior_get_empty_param_metadata,
#endif
};

#define BATTERY_TYPE_INST(n)                                                    \
    BEHAVIOR_DT_INST_DEFINE(n, behavior_battery_type_init, NULL, NULL, NULL,    \
                            POST_KERNEL, CONFIG_KERNEL_INIT_PRIORITY_DEFAULT,   \
                            &behavior_battery_type_driver_api);

DT_INST_FOREACH_STATUS_OKAY(BATTERY_TYPE_INST)
