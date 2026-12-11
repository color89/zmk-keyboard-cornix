/*
 * Cornix Dual-Mode 2.4GHz (2Mbps Direct NRF_RADIO + Hardware CRC16 + Explicit ACK)
 * and Automatic / Manual BLE+USB Fallback Driver
 *
 * Topology:
 *   - Dongle (MDBT50Q-RX, CONFIG_CORNIX_24G_ROLE_DONGLE=y):
 *       Continuous 2.4GHz PRX receiver with IRQ_CONNECT(RADIO_IRQn) (CONFIG_BT=n),
 *       1000Hz USB HID output, and wireless BLE-handoff ACK signaling.
 *   - Left (CONFIG_CORNIX_24G_SOURCE_ID=0, CONFIG_ZMK_SPLIT_ROLE_CENTRAL=y):
 *       In 2.4GHz mode: BLE advertising/scanning suppressed (0 uA BLE drain),
 *       intercepts local matrix/encoder/battery events and transmits as PTX #0.
 *       In BLE/USB mode: Native ZMK BLE Split Central + BLE HID + USB HID.
 *   - Right (CONFIG_CORNIX_24G_SOURCE_ID=1, CONFIG_ZMK_SPLIT_ROLE_CENTRAL=n):
 *       In 2.4GHz mode: BLE advertising suppressed (0 uA BLE drain),
 *       intercepts local matrix/encoder/battery events and transmits as PTX #1.
 *       In BLE mode: Native ZMK BLE Split Peripheral connecting to Left.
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
 * 2.4GHz Radio Wire Protocol (Fixed 16-byte DMA payload, 2Mbps, 2478 MHz)
 * ------------------------------------------------------------------------- */
#define CORNIX_RF_FREQ_OFFSET       78U          /* 2478 MHz: above Wi-Fi Ch 1/6/11, off BLE Adv */
#define CORNIX_RF_BASE0             0xC79B6E3DUL
#define CORNIX_RF_PREFIX0           0xA3UL
#define CORNIX_RF_WHITE_IV          0x55UL
#define CORNIX_RF_CRC_POLY          0x11021UL
#define CORNIX_RF_CRC_INIT          0xFFFFUL

#define CORNIX_MAGIC_DATA           0xC9U
#define CORNIX_MAGIC_RESUME_24G     0x24U
#define CORNIX_MAGIC_ACK            0xACU
#define CORNIX_MAGIC_GOTO_BLE       0xB1U

enum cornix_pkt_evt_type {
    CORNIX_EVT_PING = 0,
    CORNIX_EVT_POS = 1,
    CORNIX_EVT_SENSOR = 2,
    CORNIX_EVT_BATTERY = 3,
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
    NRF_RADIO->MODE = (RADIO_MODE_MODE_Nrf_2Mbit << RADIO_MODE_MODE_Pos);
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

static int16_t last_rx_seq[4] = { -1, -1, -1, -1 };
static volatile bool dongle_paused_for_ble;
static uint64_t dongle_pressed_pos_mask;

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

    uint8_t magic = prx_rx_dma_buf.magic;
    uint8_t src = prx_rx_dma_buf.source;
    uint8_t seq = prx_rx_dma_buf.seq;

    if ((magic != CORNIX_MAGIC_DATA && magic != CORNIX_MAGIC_RESUME_24G) || src >= 4U) {
        prx_start_rx_from_isr();
        return;
    }

    if (magic == CORNIX_MAGIC_RESUME_24G) {
        dongle_paused_for_ble = false;
        last_rx_seq[0] = -1;
        last_rx_seq[1] = -1;
    }

    bool paused = dongle_paused_for_ble;

    /* Prepare explicit hardware-timed ACK (130 us Default TX ramp-up guarantees PTX is in RX) */
    memset(&prx_ack_dma_buf, 0, sizeof(prx_ack_dma_buf));
    prx_ack_dma_buf.magic = paused ? CORNIX_MAGIC_GOTO_BLE : CORNIX_MAGIC_ACK;
    prx_ack_dma_buf.source = src;
    prx_ack_dma_buf.seq = seq;

    if (!paused) {
        bool is_ping = (prx_rx_dma_buf.evt_type == CORNIX_EVT_PING);
        if (is_ping || last_rx_seq[src] != (int16_t)seq) {
            last_rx_seq[src] = (int16_t)seq;

            uint32_t head = rx_ring_head;
            uint32_t next = (head + 1U) & (RX_RING_SIZE - 1U);
            if (next != rx_ring_tail) {
                rx_ring[head] = prx_rx_dma_buf;
                rx_ring_head = next;
                k_work_submit(&dongle_rx_work);
            }
        }
    }

    NRF_RADIO->MODECNF0 = (RADIO_MODECNF0_RU_Default << RADIO_MODECNF0_RU_Pos) |
                          (RADIO_MODECNF0_DTX_Center << RADIO_MODECNF0_DTX_Pos);
    NRF_RADIO->PACKETPTR = (uint32_t)&prx_ack_dma_buf;
    prx_state = PRX_STATE_TX_ACK;
    NRF_RADIO->TASKS_TXEN = 1;
}

static void dongle_release_keys_work_handler(struct k_work *work) {
    ARG_UNUSED(work);

    uint64_t mask = dongle_pressed_pos_mask;
    dongle_pressed_pos_mask = 0;

    for (uint8_t pos = 0; pos < 64U && mask != 0ULL; pos++) {
        if (mask & (1ULL << pos)) {
            mask &= ~(1ULL << pos);
            raise_zmk_position_state_changed((struct zmk_position_state_changed){
                .source = 0,
                .position = pos,
                .state = false,
                .timestamp = k_uptime_get(),
            });
        }
    }
}

static void dongle_rx_work_handler(struct k_work *work) {
    ARG_UNUSED(work);

    while (rx_ring_tail != rx_ring_head) {
        uint32_t tail = rx_ring_tail;
        struct cornix_24g_frame pkt = rx_ring[tail];
        rx_ring_tail = (tail + 1U) & (RX_RING_SIZE - 1U);

        switch (pkt.evt_type) {
        case CORNIX_EVT_POS:
            if (pkt.p0 < 64U) {
                if (pkt.p1) {
                    dongle_pressed_pos_mask |= (1ULL << pkt.p0);
                } else {
                    dongle_pressed_pos_mask &= ~(1ULL << pkt.p0);
                }
            }
            raise_zmk_position_state_changed((struct zmk_position_state_changed){
                .source = pkt.source,
                .position = pkt.p0,
                .state = (pkt.p1 != 0U),
                .timestamp = k_uptime_get(),
            });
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
                        .source = pkt.source,
                        .state_of_charge = pkt.p0,
                    });
            }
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

    uint32_t wait_us = 2500;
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

    IRQ_CONNECT(RADIO_IRQn, 1, cornix_dongle_radio_isr, NULL, 0);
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

#define GPREGRET_CMD_GOTO_BLE_FORCED   0xB1U
#define GPREGRET_CMD_GOTO_BLE_AUTO     0xB2U
#define GPREGRET_CMD_RESUME_24G        0x92U
#define GPREGRET_CMD_PROBE_24G_SILENT  0x93U

#define PTX_MAX_ATTEMPTS               6U
#define PTX_AUTO_FALLBACK_FAIL_LIMIT   4U
#define PTX_HFCLK_KEEPALIVE_MS         50U
#define PTX_BAT_SYNC_THROTTLE_MS       30000LL
#define PTX_RIGHT_UNCONN_REPROBE_MS    4500U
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
static uint8_t consecutive_tx_failures;

static int64_t last_bat_sync_ms;

static bool chord_a_down;
static bool chord_b_down;

static uint8_t pending_reboot_cmd;
static struct k_work_delayable hfclk_release_work;
static struct k_work_delayable bat_sync_work;
static struct k_work_delayable manual_chord_work;
static struct k_work_delayable mode_reboot_work;
static struct k_work_delayable ble_reprobe_work;

#if IS_ENABLED(CONFIG_BT)
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
static atomic_t host_ble_conn_count = ATOMIC_INIT(0);
#endif
static atomic_t peer_ble_conn_count = ATOMIC_INIT(0);
#endif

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
 * Refcounted HFCLK Acquisition & Automatic 50ms Idle Shutdown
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

    uint32_t wait_us = 1500;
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
 * Direct Polled 2Mbps TX + Hardware-CRC ACK Transaction (~370 us, 0 IRQs)
 * ------------------------------------------------------------------------- */
static enum ptx_tx_status ptx_send_frame_once(const struct cornix_24g_frame *frame) {
    ptx_tx_dma_buf = *frame;
    memset(&ptx_ack_dma_buf, 0, sizeof(ptx_ack_dma_buf));

    radio_apply_common_config(true);

    NRF_RADIO->PACKETPTR = (uint32_t)&ptx_tx_dma_buf;
    NRF_RADIO->EVENTS_DISABLED = 0;

    /* Lock interrupts briefly across TX->RX turnaround so we never miss Dongle's 130us ACK */
    unsigned int irq_key = irq_lock();

    NRF_RADIO->TASKS_TXEN = 1;
    uint32_t tx_wait_us = 350;
    while (!NRF_RADIO->EVENTS_DISABLED && tx_wait_us > 0) {
        k_busy_wait(2);
        tx_wait_us -= 2;
    }

    if (!NRF_RADIO->EVENTS_DISABLED) {
        NRF_RADIO->TASKS_DISABLE = 1;
        irq_unlock(irq_key);
        return PTX_TX_TIMEOUT;
    }

    /* Switch immediately to RX (40 us Fast Ramp-Up -> ready ~90 us before Dongle ACK starts) */
    NRF_RADIO->EVENTS_DISABLED = 0;
    NRF_RADIO->PACKETPTR = (uint32_t)&ptx_ack_dma_buf;
    NRF_RADIO->TASKS_RXEN = 1;

    irq_unlock(irq_key);

    /* Wait up to 480 us for 20-byte ACK frame */
    uint32_t rx_wait_us = 480;
    while (!NRF_RADIO->EVENTS_DISABLED && rx_wait_us > 0) {
        k_busy_wait(4);
        rx_wait_us -= 4;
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
#if CONFIG_CORNIX_24G_SOURCE_ID == 0
            uint32_t backoff_us = 280U * (uint32_t)(attempt + 1U);
#else
            uint32_t backoff_us = 450U * (uint32_t)(attempt + 1U) + 190U;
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
 * Background Workers: Battery Sync, Manual Chord, BLE Disconnect Re-Probe
 * ------------------------------------------------------------------------- */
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
    enum ptx_tx_status rc = ptx_transmit_with_retry(&pkt, false);
    if (rc == PTX_TX_GOTO_BLE) {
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

static bool has_active_ble_or_usb_link(void) {
#if IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
    bool usb_ready = false;
#if IS_ENABLED(CONFIG_ZMK_USB)
    usb_ready = zmk_usb_is_hid_ready();
#endif
    bool ble_host = false;
#if IS_ENABLED(CONFIG_BT)
    ble_host = (atomic_get(&host_ble_conn_count) > 0);
#endif
    return usb_ready || ble_host;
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
    if (g_mode == CORNIX_MODE_24G) {
        return;
    }
#if !IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
    /* Right half: if disconnected from Left over BLE, silently check if Dongle is active */
    if (!has_active_ble_or_usb_link()) {
        schedule_mode_reboot(GPREGRET_CMD_PROBE_24G_SILENT, 5U);
    }
#else
    if (g_mode == CORNIX_MODE_BLE_AUTO && !has_active_ble_or_usb_link()) {
        schedule_mode_reboot(GPREGRET_CMD_PROBE_24G_SILENT, 5U);
    }
#endif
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
            k_work_cancel_delayable(&ble_reprobe_work);
#endif
        } else {
            atomic_inc(&peer_ble_conn_count);
        }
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
            /* Left may have switched back to 2.4GHz Dongle mode; probe Dongle after 150 ms */
            k_work_reschedule(&ble_reprobe_work, K_MSEC(150));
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
            return ZMK_EV_EVENT_BUBBLE;
        }

        struct cornix_24g_frame pkt = {
            .magic = CORNIX_MAGIC_DATA,
            .source = CONFIG_CORNIX_24G_SOURCE_ID,
            .seq = ++ptx_seq,
            .evt_type = CORNIX_EVT_POS,
            .p0 = (uint8_t)pos_ev->position,
            .p1 = pos_ev->state ? 1U : 0U,
        };

        enum ptx_tx_status rc = ptx_transmit_with_retry(&pkt, false);
        if (rc == PTX_TX_OK) {
            consecutive_tx_failures = 0;
            if (pos_ev->state) {
                int64_t now = k_uptime_get();
                if (last_bat_sync_ms == 0 ||
                    (now - last_bat_sync_ms) >= PTX_BAT_SYNC_THROTTLE_MS) {
                    last_bat_sync_ms = now;
                    k_work_reschedule(&bat_sync_work, K_MSEC(12));
                }
            }
        } else if (rc == PTX_TX_GOTO_BLE) {
            persist_forced_ble(1U);
            schedule_mode_reboot(GPREGRET_CMD_GOTO_BLE_FORCED, 10U);
        } else {
            consecutive_tx_failures++;
            if (consecutive_tx_failures >= PTX_AUTO_FALLBACK_FAIL_LIMIT) {
                consecutive_tx_failures = 0;
                schedule_mode_reboot(GPREGRET_CMD_GOTO_BLE_AUTO, 10U);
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
            consecutive_tx_failures = 0;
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
            enum ptx_tx_status rc = ptx_transmit_with_retry(&pkt, false);
            if (rc == PTX_TX_GOTO_BLE) {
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
static int cornix_ptx_24g_init(void) {
    k_mutex_init(&ptx_tx_mutex);
    k_work_init_delayable(&hfclk_release_work, hfclk_release_work_handler);
    k_work_init_delayable(&bat_sync_work, bat_sync_work_handler);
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
        }
    } else if (cmd == GPREGRET_CMD_PROBE_24G_SILENT) {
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
        }
    } else {
        /* Cold power-on / reset button */
        if (saved_forced_ble) {
            g_mode = CORNIX_MODE_BLE_FORCED;
#if !IS_ENABLED(CONFIG_ZMK_SPLIT_ROLE_CENTRAL)
            /* If Left was already switched back to 2.4GHz while Right was powered off,
             * Right won't connect to Left over BLE; check Dongle after 4.5s if unconnected. */
            k_work_schedule(&ble_reprobe_work, K_MSEC(PTX_RIGHT_UNCONN_REPROBE_MS));
#endif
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
            }
        }
    }

    return 0;
}

SYS_INIT(cornix_ptx_24g_init, APPLICATION, 40);

#endif /* CONFIG_CORNIX_24G_ROLE_DONGLE */
