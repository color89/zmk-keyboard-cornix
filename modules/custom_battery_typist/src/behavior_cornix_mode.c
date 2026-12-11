/*
 * Cornix Wireless Mode Toggle Behavior (&cornix_mode)
 *
 * - In 2.4GHz Dongle Mode (runs on Dongle):
 *     Puts Dongle into BLE-handoff standby so both Left and Right receive
 *     GOTO_BLE (0xB1) on key release and switch together to Forced BLE/USB Mode.
 * - In Standalone BLE/USB Mode (runs on Left):
 *     Clears Forced BLE, sends RESUME_24G (0x24) to wake the Dongle, and returns
 *     Left (followed automatically by Right upon BLE link drop) to 2.4GHz Mode.
 */

#define DT_DRV_COMPAT zmk_behavior_cornix_mode

#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <drivers/behavior.h>
#include <zmk/behavior.h>

#include <cornix_24g_link.h>

#if DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT)

static int on_cornix_mode_pressed(struct zmk_behavior_binding *binding,
                                  struct zmk_behavior_binding_event event) {
    ARG_UNUSED(binding);
    ARG_UNUSED(event);

    cornix_24g_request_mode_toggle();
    return ZMK_BEHAVIOR_OPAQUE;
}

static int on_cornix_mode_released(struct zmk_behavior_binding *binding,
                                   struct zmk_behavior_binding_event event) {
    ARG_UNUSED(binding);
    ARG_UNUSED(event);
    return ZMK_BEHAVIOR_OPAQUE;
}

static const struct behavior_driver_api behavior_cornix_mode_driver_api = {
    .binding_pressed = on_cornix_mode_pressed,
    .binding_released = on_cornix_mode_released,
#if IS_ENABLED(CONFIG_ZMK_BEHAVIOR_METADATA)
    .get_parameter_metadata = zmk_behavior_get_empty_param_metadata,
#endif
};

#define CORNIX_MODE_INST(n)                                                     \
    BEHAVIOR_DT_INST_DEFINE(n, NULL, NULL, NULL, NULL, POST_KERNEL,             \
                            CONFIG_KERNEL_INIT_PRIORITY_DEFAULT,                \
                            &behavior_cornix_mode_driver_api);

DT_INST_FOREACH_STATUS_OKAY(CORNIX_MODE_INST)

#endif /* DT_HAS_COMPAT_STATUS_OKAY(DT_DRV_COMPAT) */
