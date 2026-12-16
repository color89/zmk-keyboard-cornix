/*
 * Cornix Dual-Mode 2.4GHz (1Mbps Direct NRF_RADIO + Hardware CRC16 + Explicit ACK + State Sync)
 * and Automatic / Manual BLE+USB Fallback Driver
 *
 * Topology:
 *   - Dongle (MDBT50Q-RX, CONFIG_CORNIX_24G_ROLE_DONGLE=y):
 *       Continuous 2.4GHz PRX receiver with Priority-0 RADIO_IRQn (CONFIG_BT=n),
 *       1000Hz USB HID output, per-source 64-bit key state reconciliation,
 *       and wireless BLE-handoff ACK signaling.
 *   - Left (CONFIG_CORNIX_24G_SOURCE_ID=0, CONFIG_ZMK_SPLIT_ROLE_CENTRAL=y):
 *       In 2.4GHz mode: BLE advertising/scanning suppressed (0 uA BLE drain),
 *       intercepts local matrix/encoder/battery events and transmits as PTX #0.
 *       In BLE/USB mode: Native ZMK BLE Split Central + BLE HID + USB HID.
 *   - Right (CONFIG_CORNIX_24G_SOURCE_ID=1, CONFIG_ZMK_SPLIT_ROLE_CENTRAL=n):
 *       In 2.4GHz mode: BLE advertising suppressed (0 uA BLE drain),
 *       intercepts local matrix/encoder/battery events and transmits as PTX #1.
 *       In BLE mode: Native ZMK BLE Split Peripheral connecting to Left, with
 *       automatic & keypress-triggered silent Dongle recovery whenever unconnected.
 */

#include <string.h>
#include <nrfx.h>

#include <zephyr/device.h>
#include <zephyr/drivers/clock_control/nrf_clock_control.h>
#include <zephyr/init.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/onoff.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/sys/util.h>

#if IS_ENABLED(CONFIG_BT)
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#endif

#include <zmk/battery.h>
#include <zmk/event_manager.h>
#include <zmk/events/battery_state_changed.h>
#include <zmk/events/position_state_changed.h>
#include <zmk/events/sensor_event.h>

#if IS_ENABLED(CONFIG_ZMK_USB)
#include <zmk/usb.h>
#endif

#include <cornix_24g_link.h>

LOG_MODULE_DECLARE(zmk, CONFIG_ZMK_LOG_LEVEL);

/* -------------------------------------------------------------------------
 * 2.4GHz Radio Wire Protocol (Fixed 20-byte DMA payload, 1Mbps, 2482 MHz)
 *
 * Why 1Mbps @ 2482 MHz:
 *   - Nrf_1Mbit provides +4 dB better RX sensitivity (-93 dBm vs -89 dBm) and
 *     half the receiver noise bandwidth of 2Mbps, while keeping full TX+ACK
 *     round-trip at ~580 us (< 1 ms -> full 1000Hz USB HID polling).
 *   - 2482 MHz sits inside the 2400..2483.5 MHz ISM band, 9 MHz above Wi-Fi
 *     Ch 11, outside Japanese Wi-Fi Ch 13 OFDM subcarriers (<= 2480.3 MHz),
 *     and 2 MHz clear of BLE Advertising Ch 39 (2480 MHz).
 * ------------------------------------------------------------------------- */
#define CORNIX_RF_FREQ_OFFSET       82U          /* 2482 MHz */
#define CORNIX_RF_BASE0             0xC79B6E3DUL
#define CORNIX_RF_PREFIX0           0xA3UL
#define CORNIX_RF_WHITE_IV          0x55UL
#define CORNIX_RF_CRC_POLY          0x11021UL
#define CORNIX_RF_CRC_INIT          0xFFFFUL

#define CORNIX_MAGIC_DATA           0xC9U
#define CORNIX_MAGIC_RESUME_24G     0x24U
#define CORNIX_MAGIC_ACK            0xACU
#define CORNIX_MAGIC_GOTO_BLE       0xB1U

#define CORNIX_POS_MASK_TAG         0xA5U
#define CORNIX_MAX_SOURCES          4U

enum cornix_pkt_evt_type {
    CORNIX_EVT_PING = 0,
    CORNIX_EVT_POS = 1,
    CORNIX_EVT_SENSOR = 2,
    CORNIX_EVT_BATTERY = 3,
    CORNIX_EVT_STATE_SYNC = 4,
};

/* Fixed 20-byte frame (6B header + 14B payload >= 12B zmk_sensor_channel_data) */
struct __packed cornix_24g_frame {
    uint8_t magic;
    uint8_t source;
    uint8_t seq;
    uint8_t evt_type;
    uint8_t p0;
    uint8_t p1;
    uint8_t payload[14];
};

BUILD_ASSERT(sizeof(struct cornix_24g_frame) == 20, "Radio frame must be 20 bytes");
#if IS_ENABLED(CONFIG_ZMK_SENSORS) || DT_HAS_COMPAT_STATUS_OKAY(zmk_keymap_sensors)
BUILD_ASSERT(sizeof(struct zmk_sensor_channel_data) <= 14, "Sensor channel data must fit payload");
#endif

static void radio_apply_common_config(bool fast_ramp_up) {
    NRF_RADIO->TASKS_DISABLE = 1;
    uint32_t guard = 200;
    while (NRF_RADIO->STATE != RADIO_STATE_STATE_Disabled && guard-- > 0) {
        k_busy_wait(1);
    }

    NRF_RADIO->SHORTS = (RADIO_SHORTS_READY_START_Enabled << RADIO_SHORTS_READY_START_Pos) |
                        (RADIO_SHORTS_END_DISABLE_Enabled << RADIO_SHORTS_END_DISABLE_Pos);

    NRF_RADIO->TXPOWER = (RADIO_TXPOWER_TXPOWER_Pos8dBm << RADIO_TXPOWER_TXPOWER_Pos);
    NRF_RADIO->MODE = (RADIO_MODE_MODE_Nrf_1Mbit << RADIO_MODE_MODE_Pos);
    NRF_RADIO->FREQUENCY = CORNIX_RF_FREQ_OFFSET;
    NRF_RADIO->DATAWHITEIV = CORNIX_RF_WHITE_IV;

    NRF_RADIO->BASE0 = CORNIX_RF_BASE0;
    NRF_RADIO->PREFIX0 = CORNIX_RF_PREFIX0;
    NRF_RADIO->TXADDRESS = 0;
    NRF_RADIO->RXADDRESSES = (RADIO_RXADDRESSES_ADDR0_Enabled << RADIO_RXADDRESSES_ADDR0_Pos);

    NRF_RADIO->PCNF0 = (0UL << RADIO_PCNF0_LFLEN_Pos) |
                       (0UL << RADIO_PCNF0_S0LEN_Pos) |
                       (0UL << RADIO_PCNF0_S1LEN_Pos) |
                       (RADIO_PCNF0_PLEN_8bit << RADIO_PCNF0_PLEN_Pos);

    NRF_RADIO->PCNF1 = (sizeof(struct cornix_24g_frame) << RADIO_PCNF1_MAXLEN_Pos) |
                       (sizeof(struct cornix_24g_frame) << RADIO_PCNF1_STATLEN_Pos) |
                       (4UL << RADIO_PCNF1_BALEN_Pos) |
                       (RADIO_PCNF1_ENDIAN_Big << RADIO_PCNF1_ENDIAN_Pos) |
                       (RADIO_PCNF1_WHITEEN_Enabled << RADIO_PCNF1_WHITEEN_Pos);

    NRF_RADIO->CRCCNF = (RADIO_CRCCNF_LEN_Two << RADIO_CRCCNF_LEN_Pos) |
                        (RADIO_CRCCNF_SKIPADDR_Skip << RADIO_CRCCNF_SKIPADDR_Pos);
    NRF_RADIO->CRCPOLY = CORNIX_RF_CRC_POLY;
    NRF_RADIO->CRCINIT = CORNIX_RF_CRC_INIT;

    NRF_RADIO->MODECNF0 = ((fast_ramp_up ? RADIO_MODECNF0_RU_Fast : RADIO_MODECNF0_RU_Default)
                           << RADIO_MODECNF0_RU_Pos) |
                          (RADIO_MODECNF0_DTX_Center << RADIO_MODECNF0_DTX_Pos);
}

__weak void cornix_led_indicate_mode(bool is_24g) {
    ARG_UNUSED(is_24g);
}

/* =========================================================================
 * ROLE A: 2.4GHz USB DONGLE RECEIVER (PRX)
 * ========================================================================= */
#if IS_ENABLED(CONFIG_CORNIX_24G_ROLE_DONGLE)

#define RX_RING_SIZE 32U /* Must be power of 2 */

enum prx_radio_state {
    PRX_STATE_RX = 0,
    PRX_STATE_TX_ACK = 1,
};

static struct onoff_manager *dongle_hf_mgr;
static struct onoff_client dongle_hf_cli;

static volatile enum prx_radio_state prx_state = PRX_STATE_RX;
static struct cornix_24g_frame prx_rx_dma_buf __aligned(4);
static struct cornix_24g_frame prx_ack_dma_buf __aligned(4);

static struct cornix_24g_frame rx_ring[RX_RING_SIZE];
static volatile uint32_t rx_ring_head;
static volatile uint32_t rx_ring_tail;

static int16_t last_rx_seq[CORNIX_MAX_SOURCES] = { -1, -1, -1, -1 };
static volatile bool dongle_paused_for_ble;
static uint64_t dongle_src_pos_mask[CORNIX_MAX_SOURCES];

static struct k_work dongle_rx_work;
static struct k_work dongle_release_keys_work;

static inline void prx_start_rx_from_isr(void) {
    NRF_RADIO->MODECNF0 = (RADIO_MODECNF0_RU_Fast << RADIO_MODECNF0_RU_Pos) |
                          (RADIO_MODECNF0_DTX_Center << RADIO_MODECNF0_DTX_Pos);
    NRF_RADIO->PACKETPTR = (uint32_t)&prx_rx_dma_buf;
    NRF_RADIO->EVENTS_DISABLED = 0;
    prx_state = PRX_STATE_RX;
    NRF_RADIO->TASKS_RXEN = 1;
}

static void cornix_dongle_radio_isr(const void *arg) {
    ARG_UNUSED(arg);

    if (!NRF_RADIO->EVENTS_DISABLED) {
        return;
    }
    NRF_RADIO->EVENTS_DISABLED = 0;

    if (prx_state == PRX_STATE_TX_ACK) {
        prx_start_rx_from_isr();
        return;
    }

    /* PRX_STATE_RX finished */
    if (NRF_RADIO->CRCSTATUS != 1U) {
        prx_start_rx_from_isr();
        return;
    }

    struct cornix_24g_frame rx_pkt = prx_rx_dma_buf;
    uint8_t magic = rx_pkt.magic;
    uint8_t src = rx_pkt.source;
    uint8_t seq = rx_pkt.seq;

    if ((magic != CORNIX_MAGIC_DATA && magic != CORNIX_MAGIC_RESUME_24G) ||
        src >= CORNIX_MAX_SOURCES) {
        prx_start_rx_from_isr();
        return;
    }

    if (magic == CORNIX_MAGIC_RESUME_24G) {
        dongle_paused_for_ble = false;
        for (uint8_t i = 0; i < CORNIX_MAX_SOURCES; i++) {
            last_rx_seq[i] = -1;
        }
    }

    bool paused = dongle_paused_for_ble;

    /* Start 130 us hardware TX ramp-up FIRST so kernel work scheduling overlaps in parallel */
    memset(&prx_ack_dma_buf, 0, sizeof(prx_ack_dma_buf));
    prx_ack_dma_buf.magic = paused ? CORNIX_MAGIC_GOTO_BLE : CORNIX_MAGIC_ACK;
    prx_ack_dma_buf.source = src;
    prx_ack_dma_buf.seq = seq;

    NRF_RADIO->MODECNF0 = (RADIO_MODECNF0_RU_Default << RADIO_MODECNF0_RU_Pos) |
                          (RADIO_MODECNF0_DTX_Center << RADIO_MODECNF0_DTX_Pos);
    NRF_RADIO->PACKETPTR = (uint32_t)&prx_ack_dma_buf;
    prx_state = PRX_STATE_TX_ACK;
    NRF_RADIO->TASKS_TXEN = 1;

    if (!paused) {
        bool bypass_dedup = (rx_pkt.evt_type == CORNIX_EVT_PING ||
                             rx_pkt.evt_type == CORNIX_EVT_STATE_SYNC);
        if (bypass_dedup || last_rx_seq[src] != (int16_t)seq) {
            last_rx_seq[src] = (int16_t)seq;

            uint32_t head = rx_ring_head;
            uint32_t next = (head + 1U) & (RX_RING_SIZE - 1U);
            if (next != rx_ring_tail) {
                rx_ring[head] = rx_pkt;
                rx_ring_head = next;
                k_work_submit(&dongle_rx_work);
            }
        }
    }
}

static void dongle_reconcile_source_mask(uint8_t src, const uint8_t payload[14]) {
    if (src >= CORNIX_MAX_SOURCES || payload[8] != CORNIX_POS_MASK_TAG) {
        return;
    }

    uint64_t expected_mask = 0;
    memcpy(&expected_mask, &payload[0], sizeof(expected_mask));

    uint64_t diff = dongle_src_pos_mask[src] ^ expected_mask;
    if (diff == 0ULL) {
        return;
    }

    for (uint8_t pos = 0; pos < 64U && diff != 0ULL; pos++) {
        uint64_t bit = (1ULL << pos);
        if (diff & bit) {
            diff &= ~bit;
            bool state = (expected_mask & bit) != 0ULL;
            if (state) {
                dongle_src_pos_mask[src] |= bit;
            } else {
                dongle_src_pos_mask[src] &= ~bit;
            }
            raise_zmk_position_state_changed((struct zmk_position_state_changed){
                .source = src,
                .position = pos,
                .state = state,
                .timestamp = k_uptime_get(),
            });
        }
    }
}

static void dongle_release_keys_work_handler(struct k_work *work) {
    ARG_UNUSED(work);

    for (uint8_t src = 0; src < CORNIX_MAX_SOURCES; src++) {
        uint64_t mask = dongle_src_pos_mask[src];
        dongle_src_pos_mask[src] = 0ULL;

        for (uint8_t pos = 0; pos < 64U && mask != 0ULL; pos++) {
            uint64_t bit = (1ULL << pos);
            if (mask & bit) {
                mask &= ~bit;
                raise_zmk_position_state_changed((struct zmk_position_state_changed){
                    .source = src,
                    .position = pos,
                    .state = false,
                    .timestamp = k_uptime_get(),
                });
            }
        }
    }
}

static void dongle_rx_work_handler(struct k_work *work) {
    ARG_UNUSED(work);

    while (rx_ring_tail != rx_ring_head) {
        uint32_t tail = rx_ring_tail;
        struct cornix_24g_frame pkt = rx_ring[tail];
        rx_ring_tail = (tail + 1U) & (RX_RING_SIZE - 1U);

        uint8_t src = (pkt.source < CORNIX_MAX_SOURCES) ? pkt.source : 0U;

        switch (pkt.evt_type) {
        case CORNIX_EVT_POS: {
            bool pressed = (pkt.p1 != 0U);
            if (pkt.p0 < 64U) {
                uint64_t bit = (1ULL << pkt.p0);
                bool was_pressed = (dongle_src_pos_mask[src] & bit) != 0ULL;
                if (pressed) {
                    dongle_src_pos_mask[src] |= bit;
                } else {
                    dongle_src_pos_mask[src] &= ~bit;
                }
                if (was_pressed != pressed) {
                    raise_zmk_position_state_changed((struct zmk_position_state_changed){
                        .source = src,
                        .position = pkt.p0,
                        .state = pressed,
                        .timestamp = k_uptime_get(),
                    });
                }
            } else {
                raise_zmk_position_state_changed((struct zmk_position_state_changed){
                    .source = src,
                    .position = pkt.p0,
                    .state = pressed,
                    .timestamp = k_uptime_get(),
                });
            }
            /* Reconcile any previously dropped press/release on this half */
            dongle_reconcile_source_mask(src, pkt.payload);
            break;
        }

        case CORNIX_EVT_STATE_SYNC:
            dongle_reconcile_source_mask(src, pkt.payload);
            break;

        case CORNIX_EVT_SENSOR: {
            struct zmk_sensor_event sev = {
                .sensor_index = pkt.p0,
                .channel_data_size = 1,
                .timestamp = k_uptime_get(),
            };
            memcpy(&sev.channel_data[0], pkt.payload, sizeof(sev.channel_data[0]));
            raise_zmk_sensor_event(sev);
            break;
        }

        case CORNIX_EVT_BATTERY:
        case CORNIX_EVT_PING:
            if (pkt.p0 > 0U && pkt.p0 <= 100U) {
                raise_zmk_peripheral_battery_state_changed(
                    (struct zmk_peripheral_battery_state_changed){
                        .source = src,
                        .state_of_charge = pkt.p0,
                    });
            }
            dongle_reconcile_source_mask(src, pkt.payload);
            break;

        default:
            break;
        }
    }
}

bool cornix_24g_is_active(void) {
    return !dongle_paused_for_ble;
}

enum cornix_link_mode cornix_24g_get_mode(void) {
    return CORNIX_MODE_24G;
}

enum cornix_led_notice cornix_24g_consume_boot_led_notice(void) {
    return CORNIX_LED_NOTICE_NONE;
}

void cornix_24g_request_mode_toggle(void) {
    /* Triggered by &cornix_mode on Dongle: instruct Left & Right to hand off to Forced BLE */
    dongle_paused_for_ble = true;
    k_work_submit(&dongle_release_keys_work);
}

static int cornix_dongle_24g_init(void) {
    k_work_init(&dongle_rx_work, dongle_rx_work_handler);
    k_work_init(&dongle_release_keys_work, dongle_release_keys_work_handler);

    dongle_hf_mgr = z_nrf_clock_control_get_onoff(CLOCK_CONTROL_NRF_SUBSYS_HF);
    sys_notify_init_spinwait(&dongle_hf_cli.notify);
    (void)onoff_request(dongle_hf_mgr, &dongle_hf_cli);

    uint32_t wait_us = 5000;
    while ((NRF_CLOCK->HFCLKSTAT &
            (CLOCK_HFCLKSTAT_SRC_Msk | CLOCK_HFCLKSTAT_STATE_Msk)) !=
               ((CLOCK_HFCLKSTAT_SRC_Xtal << CLOCK_HFCLKSTAT_SRC_Pos) |
                (CLOCK_HFCLKSTAT_STATE_Running << CLOCK_HFCLKSTAT_STATE_Pos)) &&
           wait_us > 0) {
        k_busy_wait(5);
        wait_us -= 5;
    }

    radio_apply_common_config(true);

    NRF_RADIO->INTENCLR = 0xFFFFFFFFUL;
    NRF_RADIO->EVENTS_DISABLED = 0;
    NRF_RADIO->INTENSET = (RADIO_INTENSET_DISABLED_Set << RADIO_INTENSET_DISABLED_Pos);

    /* Priority 0 is completely free on Dongle (CONFIG_BT=n) -> deterministic ACK turnaround */
    IRQ_CONNECT(RADIO_IRQn, 0, cornix_dongle_radio_isr, NULL, 0);
    irq_enable(RADIO_IRQn);

    NRF_RADIO->PACKETPTR = (uint32_t)&prx_rx_dma_buf;
    prx_state = PRX_STATE_RX;
    NRF_RADIO->TASKS_RXEN = 1;

    return 0;
}

SYS_INIT(cornix_dongle_24g_init, APPLICATION, 40);

/* =========================================================================
 * ROLE B: KEYBOARD HALF TRANSMITTER (PTX: Left=0, Right=1) + BLE FALLBACK
 * ========================================================================= */
#else /* !CONFIG_CORNIX_24G_ROLE_DONGLE */

/* nRF52840 GPREGRET2 is an 8-bit retention register (BITS[7:0]):
 *   0xB1         : Switch to Forced BLE
 *   0xB2         : Switch to Auto BLE fallback
 *   0x92         : Explicit resume to 2.4GHz
 *   0x40 .. 0x47 : Silent 2.4GHz Dongle probe (attempt index encoded in low 3 bits)
 */
#define GPREGRET_CMD_GOTO_BLE_FORCED   0xB1U
#define GPREGRET_CMD_GOTO_BLE_AUTO     0xB2U
#define GPREGRET_CMD_RESUME_24G        0x92U
#define GPREGRET_CMD_PROBE_24G_BASE    0x40U
#define GPREGRET_CMD_PROBE_24G_MASK    0xF8U
#define GPREGRET_MAX_AUTO_PROBES       6U

#define GPREGRET_IS_PROBE_24G(c)       (((c) & GPREGRET_CMD_PROBE_24G_MASK) == GPREGRET_CMD_PROBE_24G_BASE)
#define GPREGRET_MAKE_PROBE_24G(idx)   ((uint8_t)(GPREGRET_CMD_PROBE_24G_BASE | ((idx) & 0x07U)))

#define PTX_MAX_ATTEMPTS               12U
#define PTX_AUTO_FALLBACK_FAIL_LIMIT   10U
#define PTX_AUTO_FALLBACK_MIN_MS       3000LL
#define PTX_HFCLK_KEEPALIVE_MS         150U
#define PTX_BAT_SYNC_THROTTLE_MS       30000LL
#define PTX_REPROBE_INITIAL_MS         3500U
#define PTX_REPROBE_STEP_MS            4500U
#define PTX_KEY_WAKE_REPROBE_GUARD_MS  3500LL
#define MANUAL_CHORD_HOLD_MS           2500U

#if CONFIG_CORNIX_24G_SOURCE_ID == 0
/* Left half manual toggle chord: Top-Left outer (pos 0) + Top-Left inner (pos 5) */
#define CHORD_POS_A 0U
#define CHORD_POS_B 5U
#else
/* Right half manual toggle chord: Top-Right inner (pos 6) + Top-Right outer (pos 11) */
#define CHORD_POS_A 6U
#define CHORD_POS_B 11U
#endif

enum ptx_tx_status {
    PTX_TX_OK = 0,
    PTX_TX_GOTO_BLE = 1,
    PTX_TX_TIMEOUT = -1,
};

static enum cornix_link_mode g_mode = CORNIX_MODE_24G;
static enum cornix_led_notice g_boot_led_notice = CORNIX_LED_NOTICE_NONE;
static uint8_t saved_forced_ble;

static struct onoff_manager *ptx_hf_mgr;
static struct onoff_client ptx_hf_cli;
static bool ptx_hf_requested;
static struct k_spinlock ptx_hf_lock;
static struct k_mutex ptx_tx_mutex;

static struct cornix_24g_frame ptx_tx_dma_buf __aligned(4);
static struct cornix_24g_frame ptx_ack_dma_buf __aligned(4);
static uint8_t ptx_seq;
static uint64_t ptx_pressed_mask;

static uint8_t consecutive_tx_failures;
static int64_t first_tx_fail_ms;
static uint8_t pending_resync_retries;
static uint8_t auto_reprobe_attempt;

static int64_t last_bat_sync_ms;

static bool chord_a_down;
static bool chord_b_down;

static uint8_t pending_reboot_cmd;
static struct k_work_delayable hfclk_release_work;
static struct k_work_delayable bat_sync_work;
static struct k_work_delayable pos_resync_work;
static struct k_work_delayable manual_chord_work;
static struct k_work_delayable mode_reboot_work;
static struct k_work_delayable ble_reprobe_work;

#if IS_ENABLED(CONFIG_BT)
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
static atomic_t host_ble_conn_count = ATOMIC_INIT(0);
#endif
static atomic_t peer_ble_conn_count = ATOMIC_INIT(0);
#endif

static void ptx_attach_pressed_mask(struct cornix_24g_frame *pkt) {
    memcpy(&pkt->payload[0], &ptx_pressed_mask, sizeof(ptx_pressed_mask));
    pkt->payload[8] = CORNIX_POS_MASK_TAG;
}

/* -------------------------------------------------------------------------
 * BLE Link Layer Quiescing Wrappers (keeps BT_LL_SW_SPLIT in 0 uA Standby)
 * ------------------------------------------------------------------------- */
#if IS_ENABLED(CONFIG_BT)
#if IS_ENABLED(CONFIG_BT_BROADCASTER)
extern int __real_bt_le_adv_start(const struct bt_le_adv_param *param,
                                  const struct bt_data *ad, size_t ad_len,
                                  const struct bt_data *sd, size_t sd_len);

int __wrap_bt_le_adv_start(const struct bt_le_adv_param *param,
                           const struct bt_data *ad, size_t ad_len,
                           const struct bt_data *sd, size_t sd_len) {
    if (g_mode == CORNIX_MODE_24G) {
        return 0;
    }
    return __real_bt_le_adv_start(param, ad, ad_len, sd, sd_len);
}
#endif /* CONFIG_BT_BROADCASTER */

#if IS_ENABLED(CONFIG_BT_OBSERVER)
extern int __real_bt_le_scan_start(const struct bt_le_scan_param *param,
                                   bt_le_scan_cb_t cb);

int __wrap_bt_le_scan_start(const struct bt_le_scan_param *param,
                            bt_le_scan_cb_t cb) {
    if (g_mode == CORNIX_MODE_24G) {
        return 0;
    }
    return __real_bt_le_scan_start(param, cb);
}
#endif /* CONFIG_BT_OBSERVER */

#if IS_ENABLED(CONFIG_BT_BROADCASTER) && IS_ENABLED(CONFIG_BT_EXT_ADV)
extern int __real_bt_le_ext_adv_start(struct bt_le_ext_adv *adv,
                                      const struct bt_le_ext_adv_start_param *param);

int __wrap_bt_le_ext_adv_start(struct bt_le_ext_adv *adv,
                               const struct bt_le_ext_adv_start_param *param) {
    if (g_mode == CORNIX_MODE_24G) {
        return 0;
    }
    return __real_bt_le_ext_adv_start(adv, param);
}
#endif
#endif /* CONFIG_BT */

/* -------------------------------------------------------------------------
 * Persistent Forced-BLE NVS Setting ("cornix/fble")
 * ------------------------------------------------------------------------- */
static int cornix_settings_set(const char *name, size_t len, settings_read_cb read_cb,
                               void *cb_arg) {
    if (strcmp(name, "fble") == 0 && len == sizeof(saved_forced_ble)) {
        ssize_t rc = read_cb(cb_arg, &saved_forced_ble, sizeof(saved_forced_ble));
        return (rc >= 0) ? 0 : (int)rc;
    }
    return -ENOENT;
}

static struct settings_handler cornix_settings_conf = {
    .name = "cornix",
    .h_set = cornix_settings_set,
};

static void persist_forced_ble(uint8_t val) {
    if (saved_forced_ble != val) {
        saved_forced_ble = val;
        (void)settings_save_one("cornix/fble", &saved_forced_ble, sizeof(saved_forced_ble));
    }
}

/* -------------------------------------------------------------------------
 * Refcounted HFCLK Acquisition & Automatic 150ms Idle Shutdown
 * ------------------------------------------------------------------------- */
static void ptx_acquire_hfclk(void) {
    k_spinlock_key_t key = k_spin_lock(&ptx_hf_lock);
    if (!ptx_hf_requested) {
        sys_notify_init_spinwait(&ptx_hf_cli.notify);
        if (onoff_request(ptx_hf_mgr, &ptx_hf_cli) >= 0) {
            ptx_hf_requested = true;
        }
    }
    k_spin_unlock(&ptx_hf_lock, key);

    /* Wait up to 5 ms so slower E73 32MHz crystals never transmit on HFINT */
    uint32_t wait_us = 5000;
    while ((NRF_CLOCK->HFCLKSTAT &
            (CLOCK_HFCLKSTAT_SRC_Msk | CLOCK_HFCLKSTAT_STATE_Msk)) !=
               ((CLOCK_HFCLKSTAT_SRC_Xtal << CLOCK_HFCLKSTAT_SRC_Pos) |
                (CLOCK_HFCLKSTAT_STATE_Running << CLOCK_HFCLKSTAT_STATE_Pos)) &&
           wait_us > 0) {
        k_busy_wait(5);
        wait_us -= 5;
    }
}

static void ptx_release_hfclk_now(void) {
    k_spinlock_key_t key = k_spin_lock(&ptx_hf_lock);
    if (ptx_hf_requested) {
        (void)onoff_cancel_or_release(ptx_hf_mgr, &ptx_hf_cli);
        ptx_hf_requested = false;
    }
    k_spin_unlock(&ptx_hf_lock, key);
}

static void hfclk_release_work_handler(struct k_work *work) {
    ARG_UNUSED(work);
    ptx_release_hfclk_now();
}

/* -------------------------------------------------------------------------
 * Direct Polled 1Mbps TX + Hardware-CRC ACK Transaction (~580 us, 0 IRQs)
 * ------------------------------------------------------------------------- */
static enum ptx_tx_status ptx_send_frame_once(const struct cornix_24g_frame *frame) {
    ptx_tx_dma_buf = *frame;
    memset(&ptx_ack_dma_buf, 0, sizeof(ptx_ack_dma_buf));

    radio_apply_common_config(true);

    NRF_RADIO->PACKETPTR = (uint32_t)&ptx_tx_dma_buf;
    NRF_RADIO->EVENTS_DISABLED = 0;

    /* Lock interrupts across TX->RX turnaround so we never miss Dongle's 130us ACK */
    unsigned int irq_key = irq_lock();

    NRF_RADIO->TASKS_TXEN = 1;
    /* 1Mbps TX: 40us fast ramp-up + 224us air time = 264us -> 600us safety ceiling */
    uint32_t tx_wait_us = 600;
    while (!NRF_RADIO->EVENTS_DISABLED && tx_wait_us > 0) {
        k_busy_wait(2);
        tx_wait_us -= 2;
    }

    if (!NRF_RADIO->EVENTS_DISABLED) {
        NRF_RADIO->TASKS_DISABLE = 1;
        irq_unlock(irq_key);
        return PTX_TX_TIMEOUT;
    }

    /* Switch immediately to RX (40us Fast Ramp-Up -> ready ~90us before Dongle ACK starts) */
    NRF_RADIO->EVENTS_DISABLED = 0;
    NRF_RADIO->EVENTS_ADDRESS = 0;
    NRF_RADIO->PACKETPTR = (uint32_t)&ptx_ack_dma_buf;
    NRF_RADIO->TASKS_RXEN = 1;

    irq_unlock(irq_key);

    /* Wait up to 900us for 1Mbps 20-byte ACK frame (~354us typical) */
    uint32_t rx_wait_us = 900;
    while (!NRF_RADIO->EVENTS_DISABLED && rx_wait_us > 0) {
        k_busy_wait(4);
        rx_wait_us -= 4;
    }

    /* If preamble/address was already matched near timeout, allow frame completion */
    if (!NRF_RADIO->EVENTS_DISABLED && NRF_RADIO->EVENTS_ADDRESS) {
        uint32_t tail_wait_us = 260;
        while (!NRF_RADIO->EVENTS_DISABLED && tail_wait_us > 0) {
            k_busy_wait(4);
            tail_wait_us -= 4;
        }
    }

    if (!NRF_RADIO->EVENTS_DISABLED) {
        NRF_RADIO->TASKS_DISABLE = 1;
        uint32_t dis_guard = 100;
        while (NRF_RADIO->STATE != RADIO_STATE_STATE_Disabled && dis_guard-- > 0) {
            k_busy_wait(1);
        }
        NRF_RADIO->EVENTS_DISABLED = 0;
        return PTX_TX_TIMEOUT;
    }

    NRF_RADIO->EVENTS_DISABLED = 0;

    if (NRF_RADIO->CRCSTATUS == 1U &&
        ptx_ack_dma_buf.source == frame->source &&
        ptx_ack_dma_buf.seq == frame->seq) {
        if (ptx_ack_dma_buf.magic == CORNIX_MAGIC_ACK) {
            return PTX_TX_OK;
        }
        if (ptx_ack_dma_buf.magic == CORNIX_MAGIC_GOTO_BLE) {
            return PTX_TX_GOTO_BLE;
        }
    }

    return PTX_TX_TIMEOUT;
}

static enum ptx_tx_status ptx_transmit_with_retry(const struct cornix_24g_frame *frame,
                                                  bool release_hf_immediately) {
    k_mutex_lock(&ptx_tx_mutex, K_FOREVER);
    ptx_acquire_hfclk();

    enum ptx_tx_status status = PTX_TX_TIMEOUT;

    for (uint8_t attempt = 0; attempt < PTX_MAX_ATTEMPTS; attempt++) {
        status = ptx_send_frame_once(frame);
        if (status != PTX_TX_TIMEOUT) {
            break;
        }
        if (attempt + 1U < PTX_MAX_ATTEMPTS) {
            uint32_t jitter_us = ((uint32_t)(frame->seq ^ (attempt * 37U)) & 0x07U) * 60U;
#if CONFIG_CORNIX_24G_SOURCE_ID == 0
            uint32_t backoff_us = 320U * (uint32_t)(attempt + 1U) + jitter_us;
#else
            uint32_t backoff_us = 430U * (uint32_t)(attempt + 1U) + 210U + jitter_us;
#endif
            k_busy_wait(backoff_us);
        }
    }

    if (release_hf_immediately) {
        ptx_release_hfclk_now();
    } else {
        k_work_reschedule(&hfclk_release_work, K_MSEC(PTX_HFCLK_KEEPALIVE_MS));
    }

    k_mutex_unlock(&ptx_tx_mutex);
    return status;
}

static void ptx_mark_tx_success(void) {
    consecutive_tx_failures = 0;
    first_tx_fail_ms = 0;
    pending_resync_retries = 0;
    k_work_cancel_delayable(&pos_resync_work);
}

/* -------------------------------------------------------------------------
 * Mode Transition via Clean Warm Reset (GPREGRET2)
 * ------------------------------------------------------------------------- */
static void schedule_mode_reboot(uint8_t gpregret_cmd, uint32_t delay_ms) {
    pending_reboot_cmd = gpregret_cmd;
    k_work_reschedule(&mode_reboot_work, K_MSEC(delay_ms));
}

static void mode_reboot_work_handler(struct k_work *work) {
    ARG_UNUSED(work);
    ptx_release_hfclk_now();
    NRF_POWER->GPREGRET2 = pending_reboot_cmd;
    sys_reboot(SYS_REBOOT_WARM);
}

void cornix_24g_request_mode_toggle(void) {
    if (g_mode == CORNIX_MODE_24G) {
        persist_forced_ble(1U);
        schedule_mode_reboot(GPREGRET_CMD_GOTO_BLE_FORCED, 20U);
    } else {
        persist_forced_ble(0U);
        schedule_mode_reboot(GPREGRET_CMD_RESUME_24G, 20U);
    }
}

bool cornix_24g_is_active(void) {
    return (g_mode == CORNIX_MODE_24G);
}

enum cornix_link_mode cornix_24g_get_mode(void) {
    return g_mode;
}

enum cornix_led_notice cornix_24g_consume_boot_led_notice(void) {
    enum cornix_led_notice n = g_boot_led_notice;
    g_boot_led_notice = CORNIX_LED_NOTICE_NONE;
    return n;
}

/* -------------------------------------------------------------------------
 * Background Workers: State Resync, Battery Sync, Manual Chord, BLE Re-Probe
 * ------------------------------------------------------------------------- */
static void pos_resync_work_handler(struct k_work *work) {
    ARG_UNUSED(work);
    if (g_mode != CORNIX_MODE_24G || pending_resync_retries == 0U) {
        return;
    }

    struct cornix_24g_frame pkt = {
        .magic = CORNIX_MAGIC_DATA,
        .source = CONFIG_CORNIX_24G_SOURCE_ID,
        .seq = ++ptx_seq,
        .evt_type = CORNIX_EVT_STATE_SYNC,
    };
    ptx_attach_pressed_mask(&pkt);

    enum ptx_tx_status rc = ptx_transmit_with_retry(&pkt, false);
    if (rc == PTX_TX_OK) {
        ptx_mark_tx_success();
    } else if (rc == PTX_TX_GOTO_BLE) {
        persist_forced_ble(1U);
        schedule_mode_reboot(GPREGRET_CMD_GOTO_BLE_FORCED, 10U);
    } else {
        pending_resync_retries--;
        if (pending_resync_retries > 0U) {
            uint32_t next_ms = (pending_resync_retries == 2U) ? 60U : 140U;
            k_work_reschedule(&pos_resync_work, K_MSEC(next_ms));
        }
    }
}

static void bat_sync_work_handler(struct k_work *work) {
    ARG_UNUSED(work);
    if (g_mode != CORNIX_MODE_24G) {
        return;
    }

    uint8_t soc = zmk_battery_state_of_charge();
    if (soc == 0U) {
        last_bat_sync_ms = 0;
        return;
    }

    struct cornix_24g_frame pkt = {
        .magic = CORNIX_MAGIC_DATA,
        .source = CONFIG_CORNIX_24G_SOURCE_ID,
        .seq = ++ptx_seq,
        .evt_type = CORNIX_EVT_BATTERY,
        .p0 = soc,
    };
    ptx_attach_pressed_mask(&pkt);

    enum ptx_tx_status rc = ptx_transmit_with_retry(&pkt, false);
    if (rc == PTX_TX_OK) {
        ptx_mark_tx_success();
    } else if (rc == PTX_TX_GOTO_BLE) {
        persist_forced_ble(1U);
        schedule_mode_reboot(GPREGRET_CMD_GOTO_BLE_FORCED, 10U);
    }
}

static void manual_chord_work_handler(struct k_work *work) {
    ARG_UNUSED(work);
    if (chord_a_down && chord_b_down) {
        cornix_24g_request_mode_toggle();
    }
}

static bool has_any_ble_or_usb_activity(void) {
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
    bool usb_ready = false;
#if IS_ENABLED(CONFIG_ZMK_USB)
    usb_ready = zmk_usb_is_hid_ready();
#endif
    bool ble_any = false;
#if IS_ENABLED(CONFIG_BT)
    /* Includes both host BLE connections AND BLE split connection to Right half */
    ble_any = (atomic_get(&host_ble_conn_count) > 0) ||
              (atomic_get(&peer_ble_conn_count) > 0);
#endif
    return usb_ready || ble_any;
#else
#if IS_ENABLED(CONFIG_BT)
    return (atomic_get(&peer_ble_conn_count) > 0);
#else
    return false;
#endif
#endif
}

static void ble_reprobe_work_handler(struct k_work *work) {
    ARG_UNUSED(work);
    if (g_mode == CORNIX_MODE_24G || (chord_a_down && chord_b_down)) {
        return;
    }
    if (!has_any_ble_or_usb_activity()) {
        uint8_t next_idx = (auto_reprobe_attempt < GPREGRET_MAX_AUTO_PROBES)
                               ? (auto_reprobe_attempt + 1U)
                               : GPREGRET_MAX_AUTO_PROBES;
        schedule_mode_reboot(GPREGRET_MAKE_PROBE_24G(next_idx), 5U);
    }
}

#if IS_ENABLED(CONFIG_BT)
static void cornix_bt_connected(struct bt_conn *conn, uint8_t err) {
    if (err != 0U || g_mode == CORNIX_MODE_24G) {
        return;
    }
    struct bt_conn_info info;
    if (bt_conn_get_info(conn, &info) == 0) {
        if (info.role == BT_CONN_ROLE_PERIPHERAL) {
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
            atomic_inc(&host_ble_conn_count);
#else
            atomic_inc(&peer_ble_conn_count);
#endif
        } else {
            atomic_inc(&peer_ble_conn_count);
        }
        k_work_cancel_delayable(&ble_reprobe_work);
    }
}

static void cornix_bt_disconnected(struct bt_conn *conn, uint8_t reason) {
    ARG_UNUSED(reason);
    if (g_mode == CORNIX_MODE_24G) {
        return;
    }
    struct bt_conn_info info;
    if (bt_conn_get_info(conn, &info) == 0) {
        if (info.role == BT_CONN_ROLE_PERIPHERAL) {
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
            if (atomic_get(&host_ble_conn_count) > 0) {
                atomic_dec(&host_ble_conn_count);
            }
#else
            if (atomic_get(&peer_ble_conn_count) > 0) {
                atomic_dec(&peer_ble_conn_count);
            }
            /* Left may have switched back to 2.4GHz Dongle mode; probe Dongle after 200 ms */
            auto_reprobe_attempt = 0U;
            k_work_reschedule(&ble_reprobe_work, K_MSEC(200));
#endif
        } else {
            if (atomic_get(&peer_ble_conn_count) > 0) {
                atomic_dec(&peer_ble_conn_count);
            }
        }
    }
}

BT_CONN_CB_DEFINE(cornix_dual_bt_cb) = {
    .connected = cornix_bt_connected,
    .disconnected = cornix_bt_disconnected,
};
#endif /* CONFIG_BT */

/* -------------------------------------------------------------------------
 * High-Priority ZMK Event Interceptor (named a00_* to sort first)
 * ------------------------------------------------------------------------- */
static void update_manual_chord_state(uint32_t position, bool pressed) {
    if (position == CHORD_POS_A) {
        chord_a_down = pressed;
    } else if (position == CHORD_POS_B) {
        chord_b_down = pressed;
    } else if (pressed) {
        /* Any other key pressed cancels an in-progress chord hold */
        k_work_cancel_delayable(&manual_chord_work);
        return;
    }

    if (chord_a_down && chord_b_down) {
        k_work_cancel_delayable(&ble_reprobe_work);
        k_work_reschedule(&manual_chord_work, K_MSEC(MANUAL_CHORD_HOLD_MS));
    } else {
        k_work_cancel_delayable(&manual_chord_work);
    }
}

static int a00_cornix_24g_listener(const zmk_event_t *eh) {
    const struct zmk_position_state_changed *pos_ev = as_zmk_position_state_changed(eh);
    if (pos_ev != NULL) {
        update_manual_chord_state(pos_ev->position, pos_ev->state);

        if (g_mode != CORNIX_MODE_24G) {
            /* Self-healing wake probe: if unconnected to any BLE peer/host in BLE_AUTO
             * (or on Right when Left is already on 2.4GHz Dongle), tapping any key
             * silently checks whether the 2.4GHz Dongle is now reachable. */
            if (pos_ev->state &&
                !(chord_a_down && chord_b_down) &&
                !has_any_ble_or_usb_activity() &&
                k_uptime_get() >= PTX_KEY_WAKE_REPROBE_GUARD_MS &&
                (g_mode == CORNIX_MODE_BLE_AUTO || !IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL))) {
                auto_reprobe_attempt = GPREGRET_MAX_AUTO_PROBES - 1U;
                k_work_reschedule(&ble_reprobe_work, K_MSEC(120));
            }
            return ZMK_EV_EVENT_BUBBLE;
        }

        if (pos_ev->position < 64U) {
            uint64_t bit = (1ULL << pos_ev->position);
            if (pos_ev->state) {
                ptx_pressed_mask |= bit;
            } else {
                ptx_pressed_mask &= ~bit;
            }
        }

        struct cornix_24g_frame pkt = {
            .magic = CORNIX_MAGIC_DATA,
            .source = CONFIG_CORNIX_24G_SOURCE_ID,
            .seq = ++ptx_seq,
            .evt_type = CORNIX_EVT_POS,
            .p0 = (uint8_t)pos_ev->position,
            .p1 = pos_ev->state ? 1U : 0U,
        };
        ptx_attach_pressed_mask(&pkt);

        enum ptx_tx_status rc = ptx_transmit_with_retry(&pkt, false);
        if (rc == PTX_TX_OK) {
            ptx_mark_tx_success();
            if (pos_ev->state) {
                int64_t now = k_uptime_get();
                if (last_bat_sync_ms == 0 ||
                    (now - last_bat_sync_ms) >= PTX_BAT_SYNC_THROTTLE_MS) {
                    last_bat_sync_ms = now;
                    k_work_reschedule(&bat_sync_work, K_MSEC(15));
                }
            }
        } else if (rc == PTX_TX_GOTO_BLE) {
            persist_forced_ble(1U);
            schedule_mode_reboot(GPREGRET_CMD_GOTO_BLE_FORCED, 10U);
        } else {
            /* Schedule rapid background state resync so a momentary RF fade never sticks a key */
            pending_resync_retries = 3U;
            k_work_reschedule(&pos_resync_work, K_MSEC(25));

            int64_t now = k_uptime_get();
            if (consecutive_tx_failures == 0U) {
                first_tx_fail_ms = now;
            }
            if (consecutive_tx_failures < 250U) {
                consecutive_tx_failures++;
            }

            /* Require BOTH >= 10 failed packets AND >= 3.0s continuous outage + failed PING */
            if (consecutive_tx_failures >= PTX_AUTO_FALLBACK_FAIL_LIMIT &&
                (now - first_tx_fail_ms) >= PTX_AUTO_FALLBACK_MIN_MS) {
                struct cornix_24g_frame check_ping = {
                    .magic = CORNIX_MAGIC_DATA,
                    .source = CONFIG_CORNIX_24G_SOURCE_ID,
                    .seq = ++ptx_seq,
                    .evt_type = CORNIX_EVT_PING,
                    .p0 = zmk_battery_state_of_charge(),
                };
                ptx_attach_pressed_mask(&check_ping);

                enum ptx_tx_status ping_rc = ptx_transmit_with_retry(&check_ping, false);
                if (ping_rc == PTX_TX_OK) {
                    ptx_mark_tx_success();
                } else if (ping_rc == PTX_TX_GOTO_BLE) {
                    persist_forced_ble(1U);
                    schedule_mode_reboot(GPREGRET_CMD_GOTO_BLE_FORCED, 10U);
                } else {
                    consecutive_tx_failures = 0U;
                    first_tx_fail_ms = 0;
                    schedule_mode_reboot(GPREGRET_CMD_GOTO_BLE_AUTO, 10U);
                }
            }
        }

        return ZMK_EV_EVENT_HANDLED;
    }

    const struct zmk_sensor_event *sens_ev = as_zmk_sensor_event(eh);
    if (sens_ev != NULL) {
        if (g_mode != CORNIX_MODE_24G) {
            return ZMK_EV_EVENT_BUBBLE;
        }

        struct cornix_24g_frame pkt = {
            .magic = CORNIX_MAGIC_DATA,
            .source = CONFIG_CORNIX_24G_SOURCE_ID,
            .seq = ++ptx_seq,
            .evt_type = CORNIX_EVT_SENSOR,
            .p0 = sens_ev->sensor_index,
        };
        if (sens_ev->channel_data_size > 0) {
            memcpy(pkt.payload, &sens_ev->channel_data[0], sizeof(sens_ev->channel_data[0]));
        }

        enum ptx_tx_status rc = ptx_transmit_with_retry(&pkt, false);
        if (rc == PTX_TX_OK) {
            ptx_mark_tx_success();
        } else if (rc == PTX_TX_GOTO_BLE) {
            persist_forced_ble(1U);
            schedule_mode_reboot(GPREGRET_CMD_GOTO_BLE_FORCED, 10U);
        }

        return ZMK_EV_EVENT_HANDLED;
    }

    const struct zmk_battery_state_changed *bat_ev = as_zmk_battery_state_changed(eh);
    if (bat_ev != NULL) {
        if (g_mode == CORNIX_MODE_24G && bat_ev->state_of_charge > 0U) {
            struct cornix_24g_frame pkt = {
                .magic = CORNIX_MAGIC_DATA,
                .source = CONFIG_CORNIX_24G_SOURCE_ID,
                .seq = ++ptx_seq,
                .evt_type = CORNIX_EVT_BATTERY,
                .p0 = bat_ev->state_of_charge,
            };
            ptx_attach_pressed_mask(&pkt);

            enum ptx_tx_status rc = ptx_transmit_with_retry(&pkt, false);
            if (rc == PTX_TX_OK) {
                ptx_mark_tx_success();
            } else if (rc == PTX_TX_GOTO_BLE) {
                persist_forced_ble(1U);
                schedule_mode_reboot(GPREGRET_CMD_GOTO_BLE_FORCED, 10U);
            }
        }
        /* Always bubble battery events so local WS2812 low-battery LED warning works */
        return ZMK_EV_EVENT_BUBBLE;
    }

    return ZMK_EV_EVENT_BUBBLE;
}

ZMK_LISTENER(a00_cornix_24g, a00_cornix_24g_listener);
ZMK_SUBSCRIPTION(a00_cornix_24g, zmk_position_state_changed);
ZMK_SUBSCRIPTION(a00_cornix_24g, zmk_sensor_event);
ZMK_SUBSCRIPTION(a00_cornix_24g, zmk_battery_state_changed);

/* -------------------------------------------------------------------------
 * Early Boot Initialization (Priority 40: runs BEFORE zmk_ble_init at 50)
 * ------------------------------------------------------------------------- */
static void schedule_right_ble_auto_reprobe_if_needed(uint32_t delay_ms) {
#if !IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
    if (auto_reprobe_attempt < GPREGRET_MAX_AUTO_PROBES) {
        k_work_schedule(&ble_reprobe_work, K_MSEC(delay_ms));
    }
#else
    ARG_UNUSED(delay_ms);
#endif
}

static int cornix_ptx_24g_init(void) {
    k_mutex_init(&ptx_tx_mutex);
    k_work_init_delayable(&hfclk_release_work, hfclk_release_work_handler);
    k_work_init_delayable(&bat_sync_work, bat_sync_work_handler);
    k_work_init_delayable(&pos_resync_work, pos_resync_work_handler);
    k_work_init_delayable(&manual_chord_work, manual_chord_work_handler);
    k_work_init_delayable(&mode_reboot_work, mode_reboot_work_handler);
    k_work_init_delayable(&ble_reprobe_work, ble_reprobe_work_handler);

    ptx_hf_mgr = z_nrf_clock_control_get_onoff(CLOCK_CONTROL_NRF_SUBSYS_HF);

    uint8_t cmd = (uint8_t)(NRF_POWER->GPREGRET2 & 0xFFU);
    NRF_POWER->GPREGRET2 = 0U;

    if (settings_subsys_init() == 0) {
        (void)settings_register(&cornix_settings_conf);
        (void)settings_load_subtree("cornix");
    }

    if (cmd == GPREGRET_CMD_GOTO_BLE_FORCED) {
        persist_forced_ble(1U);
        g_mode = CORNIX_MODE_BLE_FORCED;
        g_boot_led_notice = CORNIX_LED_NOTICE_BLE;
    } else if (cmd == GPREGRET_CMD_GOTO_BLE_AUTO) {
        g_mode = CORNIX_MODE_BLE_AUTO;
        g_boot_led_notice = CORNIX_LED_NOTICE_BLE;
        auto_reprobe_attempt = 0U;
        schedule_right_ble_auto_reprobe_if_needed(PTX_REPROBE_INITIAL_MS);
    } else if (cmd == GPREGRET_CMD_RESUME_24G) {
        persist_forced_ble(0U);
        struct cornix_24g_frame ping = {
            .magic = CORNIX_MAGIC_RESUME_24G,
            .source = CONFIG_CORNIX_24G_SOURCE_ID,
            .seq = ++ptx_seq,
            .evt_type = CORNIX_EVT_PING,
            .p0 = zmk_battery_state_of_charge(),
        };
        if (ptx_transmit_with_retry(&ping, true) == PTX_TX_OK) {
            g_mode = CORNIX_MODE_24G;
            g_boot_led_notice = CORNIX_LED_NOTICE_24G;
            k_work_schedule(&bat_sync_work, K_MSEC(2000));
        } else {
            g_mode = CORNIX_MODE_BLE_AUTO;
            g_boot_led_notice = CORNIX_LED_NOTICE_BLE;
            auto_reprobe_attempt = 0U;
            schedule_right_ble_auto_reprobe_if_needed(PTX_REPROBE_INITIAL_MS);
        }
    } else if (GPREGRET_IS_PROBE_24G(cmd)) {
        auto_reprobe_attempt = (uint8_t)(cmd & 0x07U);
        struct cornix_24g_frame ping = {
            .magic = CORNIX_MAGIC_DATA,
            .source = CONFIG_CORNIX_24G_SOURCE_ID,
            .seq = ++ptx_seq,
            .evt_type = CORNIX_EVT_PING,
            .p0 = zmk_battery_state_of_charge(),
        };
        if (ptx_transmit_with_retry(&ping, true) == PTX_TX_OK) {
            persist_forced_ble(0U);
            g_mode = CORNIX_MODE_24G;
            g_boot_led_notice = CORNIX_LED_NOTICE_24G;
            k_work_schedule(&bat_sync_work, K_MSEC(2000));
        } else {
            g_mode = saved_forced_ble ? CORNIX_MODE_BLE_FORCED : CORNIX_MODE_BLE_AUTO;
            g_boot_led_notice = CORNIX_LED_NOTICE_SILENT;
            schedule_right_ble_auto_reprobe_if_needed(PTX_REPROBE_STEP_MS);
        }
    } else {
        /* Cold power-on / reset button */
        if (saved_forced_ble) {
            g_mode = CORNIX_MODE_BLE_FORCED;
            auto_reprobe_attempt = 0U;
            /* If Left was already switched back to 2.4GHz while Right was powered off,
             * Right won't connect to Left over BLE; check Dongle after 4.5s if unconnected. */
            schedule_right_ble_auto_reprobe_if_needed(PTX_REPROBE_STEP_MS);
        } else {
            struct cornix_24g_frame ping = {
                .magic = CORNIX_MAGIC_DATA,
                .source = CONFIG_CORNIX_24G_SOURCE_ID,
                .seq = ++ptx_seq,
                .evt_type = CORNIX_EVT_PING,
                .p0 = zmk_battery_state_of_charge(),
            };
            if (ptx_transmit_with_retry(&ping, true) == PTX_TX_OK) {
                g_mode = CORNIX_MODE_24G;
                k_work_schedule(&bat_sync_work, K_MSEC(2000));
            } else {
                g_mode = CORNIX_MODE_BLE_AUTO;
                auto_reprobe_attempt = 0U;
                schedule_right_ble_auto_reprobe_if_needed(PTX_REPROBE_INITIAL_MS);
            }
        }
    }

    return 0;
}

SYS_INIT(cornix_ptx_24g_init, APPLICATION, 40);

#endif /* CONFIG_CORNIX_24G_ROLE_DONGLE */
