/*
 * NZ Lithium - BL602 BLE CENTRAL bridge (Mode A) for the JK BMS WiFi dongle.
 *
 * For packs we cannot wire into the GPS/UART port: the dongle connects to the
 * JK BMS *over the BMS's own BLE* (dongle = central / GATT client on FFE0/FFE1),
 * pulls the JK02 cell-info (0x96) and device-info (0x97) frames, and hands them
 * to the driver (JK_OnBleFrame) which fills the SAME globals the Modbus path
 * fills. The app then reads the data over WiFi via /nzl/ endpoints - UNCHANGED.
 *
 *     JK BMS --BLE(FFE0/FFE1)--> DONGLE(central) --WiFi(/nzl)--> app
 *
 * This is the reliable single-BLE-link architecture: we never hold a second BLE
 * link (the app is on WiFi), so we don't stack BLE+BLE+WiFi on the one radio.
 *
 * Coexistence with the peripheral in obk_ble.c: bt_conn_cb fires for BOTH roles,
 * so obk_ble.c's nzl_connected/nzl_disconnected call OBK_BLE_Central_OwnsConn()
 * and, if it is OUR link to the BMS, hand off here instead of treating it as the
 * app connecting. While our central link is up we keep peripheral advertising
 * OFF (app uses WiFi); when searching we let obk_ble.c advertise for config.
 *
 * ALL of this file is gated by NZL_BLE_BRIDGE (set only by the bridge CI build).
 * See platforms/BL602/BLE_CENTRAL_BRIDGE.md.
 */

#include <stdint.h>
#include <string.h>
#include <stdio.h>

#if defined(NZL_BLE_BRIDGE)

#include <FreeRTOS.h>
#include <task.h>

#include "bluetooth.h"
#include "hci_driver.h"
#include "ble_lib_api.h"
#include "conn.h"
#include "gatt.h"
#include "uuid.h"

/* Driver side (src/driver/drv_jkbms.c): receive a reassembled JK frame, and
   fetch/learn the adopted target BMS. */
extern void JK_OnBleFrame(const unsigned char *f, int n);
/* Return 1 and fill a[6] (BLE MAC, little-endian as Zephyr stores it) if the
   user has adopted a target pack; 0 if none set yet (then we bench-adopt the
   strongest JK FFE0 advertiser). */
extern int  JK_GetBridgeTarget(unsigned char a[6]);
/* Report the pack we locked onto back to the driver (for /nzl/id + adoption). */
extern void JK_SetBridgeLocked(const unsigned char a[6], int locked);

/* Peripheral side (obk_ble.c): pause/resume app-facing advertising so central
   and peripheral never run concurrently in Mode A. */
extern void OBK_BLE_PeripheralAdv(int on);

#define JK_SVC_UUID  BT_UUID_DECLARE_16(0xFFE0)
#define JK_CHR_UUID  BT_UUID_DECLARE_16(0xFFE1)
#define JK_CCC_UUID  BT_UUID_DECLARE_16(0x2902)

#define JK_FRAME_LEN   300        /* JK02 frames are 300 bytes (bench-confirm)   */
#define RX_CAP         512        /* reassembly ring: >= one frame + a chunk     */
#define POLL_PERIOD_MS 1000       /* re-poll 0x96 at ~1 Hz, like the JK app      */
#define STALE_MS       5000       /* no frame this long -> treat link as stale   */

/* ---- state ------------------------------------------------------------- */
typedef enum { ST_IDLE, ST_SCAN, ST_CONNECTING, ST_DISCOVER, ST_SUBSCRIBE,
               ST_RUN } cstate_t;

static volatile cstate_t s_state = ST_IDLE;
static struct bt_conn   *s_bms   = NULL;          /* our link to the BMS        */
static bt_addr_le_t      s_target;                /* adopted pack address       */
static int               s_have_target = 0;

static uint16_t s_ffe1_handle = 0;                /* FFE1 value handle          */
static uint16_t s_ffe1_ccc    = 0;                /* FFE1 CCC handle            */

static struct bt_gatt_discover_params  s_disc;
static struct bt_gatt_subscribe_params s_sub;
static struct bt_uuid_16 s_disc_uuid;             /* mutable uuid for discovery */

static uint8_t  s_rx[RX_CAP];
static int      s_rxlen = 0;
static uint32_t s_last_frame_ms = 0;
static uint32_t s_last_poll_ms  = 0;
static int      s_sent_devinfo  = 0;
static int      s_backoff_ms    = 0;

static uint32_t now_ms(void) { return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS); }

/* JK 20-byte command: AA 55 90 EB <cmd> 00 [13x00 auth] <crc>. First-connect
   auth = all zeros (works per jkbms-protocol). CRC = sum(bytes[0..18]) & 0xFF. */
static void jk_build_cmd(uint8_t cmd, uint8_t out[20]) {
    int i, s = 0;
    memset(out, 0, 20);
    out[0]=0xAA; out[1]=0x55; out[2]=0x90; out[3]=0xEB; out[4]=cmd; out[5]=0x00;
    for (i=0;i<19;i++) s += out[i];
    out[19] = (uint8_t)(s & 0xFF);
}

static void jk_write_cmd(uint8_t cmd) {
    uint8_t c[20];
    if (!s_bms || !s_ffe1_handle) return;
    jk_build_cmd(cmd, c);
    /* JK FFE1 takes Write Command (no response). */
    bt_gatt_write_without_response(s_bms, s_ffe1_handle, c, sizeof(c), false);
}

/* ---- notification reassembly ------------------------------------------- */
/* JK streams FFE1 notifications; frames start with SOF 55 AA EB 90 and run
   JK_FRAME_LEN bytes. Accumulate, align to SOF, dispatch whole frames. */
static void rx_reset(void) { s_rxlen = 0; }

static void rx_feed(const uint8_t *d, int n) {
    int i;
    if (n <= 0) return;
    if (s_rxlen + n > RX_CAP) {            /* overflow guard: resync on SOF */
        rx_reset();
    }
    if (s_rxlen + n > RX_CAP) return;      /* still too big: drop this chunk */
    memcpy(s_rx + s_rxlen, d, n);
    s_rxlen += n;

    for (;;) {
        /* find SOF */
        int sof = -1;
        for (i = 0; i + 4 <= s_rxlen; i++) {
            if (s_rx[i]==0x55 && s_rx[i+1]==0xAA && s_rx[i+2]==0xEB && s_rx[i+3]==0x90) { sof = i; break; }
        }
        if (sof < 0) {                      /* no SOF: keep only the last 3 bytes */
            if (s_rxlen > 3) { memmove(s_rx, s_rx + s_rxlen - 3, 3); s_rxlen = 3; }
            return;
        }
        if (sof > 0) { memmove(s_rx, s_rx + sof, s_rxlen - sof); s_rxlen -= sof; }
        if (s_rxlen < JK_FRAME_LEN) return; /* wait for the rest of the frame   */

        JK_OnBleFrame(s_rx, JK_FRAME_LEN);
        s_last_frame_ms = now_ms();
        memmove(s_rx, s_rx + JK_FRAME_LEN, s_rxlen - JK_FRAME_LEN);
        s_rxlen -= JK_FRAME_LEN;
    }
}

static u8_t on_notify(struct bt_conn *conn, struct bt_gatt_subscribe_params *params,
                      const void *data, u16_t length) {
    (void)conn; (void)params;
    if (!data) { s_sub.value_handle = 0; return BT_GATT_ITER_STOP; }  /* unsubscribed */
    rx_feed((const uint8_t *)data, (int)length);
    return BT_GATT_ITER_CONTINUE;
}

/* ---- GATT discovery (FFE0 -> FFE1 -> CCC) ------------------------------ */
static u8_t on_discover(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                        struct bt_gatt_discover_params *params) {
    if (!attr) { printf("[NZLC] discover done (handle=%u)\r\n", s_ffe1_handle); return BT_GATT_ITER_STOP; }

    if (params->type == BT_GATT_DISCOVER_PRIMARY) {
        /* found FFE0 service: now discover the FFE1 characteristic inside it */
        struct bt_gatt_service_val *svc = (struct bt_gatt_service_val *)attr->user_data;
        s_disc_uuid.uuid.type = BT_UUID_TYPE_16;
        s_disc_uuid.val = 0xFFE1;
        s_disc.uuid = &s_disc_uuid.uuid;
        s_disc.start_handle = attr->handle + 1;
        s_disc.end_handle   = svc->end_handle;
        s_disc.type = BT_GATT_DISCOVER_CHARACTERISTIC;
        bt_gatt_discover(conn, &s_disc);
        return BT_GATT_ITER_STOP;
    }
    if (params->type == BT_GATT_DISCOVER_CHARACTERISTIC) {
        /* char value handle = decl handle + 1 */
        s_ffe1_handle = bt_gatt_attr_value_handle(attr);
        /* now find the CCC descriptor just after the value */
        s_disc_uuid.uuid.type = BT_UUID_TYPE_16;
        s_disc_uuid.val = 0x2902;
        s_disc.uuid = &s_disc_uuid.uuid;
        s_disc.start_handle = s_ffe1_handle + 1;
        s_disc.end_handle   = 0xffff;
        s_disc.type = BT_GATT_DISCOVER_DESCRIPTOR;
        bt_gatt_discover(conn, &s_disc);
        return BT_GATT_ITER_STOP;
    }
    if (params->type == BT_GATT_DISCOVER_DESCRIPTOR) {
        s_ffe1_ccc = attr->handle;
        /* subscribe (clean struct each time: clears flags/node from a prior link) */
        memset(&s_sub, 0, sizeof(s_sub));
        s_sub.notify = on_notify;
        s_sub.value_handle = s_ffe1_handle;
        s_sub.ccc_handle = s_ffe1_ccc;
        s_sub.value = BT_GATT_CCC_NOTIFY;
        if (bt_gatt_subscribe(conn, &s_sub) == 0) {
            s_state = ST_RUN;
            s_sent_devinfo = 0;
            s_last_poll_ms = 0;
            printf("[NZLC] subscribed (val=%u ccc=%u) -> RUN\r\n", s_ffe1_handle, s_ffe1_ccc);
        } else {
            printf("[NZLC] subscribe FAILED\r\n");
        }
        return BT_GATT_ITER_STOP;
    }
    return BT_GATT_ITER_STOP;
}

static void start_discovery(struct bt_conn *conn) {
    s_ffe1_handle = 0; s_ffe1_ccc = 0; rx_reset();
    memset(&s_disc, 0, sizeof(s_disc));   /* clean _req etc. across reconnects */
    s_disc_uuid.uuid.type = BT_UUID_TYPE_16;
    s_disc_uuid.val = 0xFFE0;
    s_disc.uuid = &s_disc_uuid.uuid;
    s_disc.func = on_discover;
    s_disc.start_handle = 0x0001;
    s_disc.end_handle   = 0xffff;
    s_disc.type = BT_GATT_DISCOVER_PRIMARY;
    s_state = ST_DISCOVER;
    if (bt_gatt_discover(conn, &s_disc) != 0) { printf("[NZLC] discover start FAIL\r\n"); }
}

/* ---- scanning ---------------------------------------------------------- */
/* Accept the adopted target by address; if none adopted, accept the first
   advertiser whose data carries the FFE0 service UUID (bench adoption).
   Parsed with the stack's bt_data_parse (no net_buf internals). */
static bool adv_find_ffe0_cb(struct bt_data *d, void *user_data) {
    int *found = (int *)user_data;
    if (d->type == BT_DATA_UUID16_ALL || d->type == BT_DATA_UUID16_SOME) {
        int i;
        for (i = 0; i + 1 < d->data_len; i += 2) {
            if (d->data[i] == 0xE0 && d->data[i+1] == 0xFF) { *found = 1; return false; }
        }
    }
    return true;   /* keep parsing remaining AD structures */
}
static int adv_has_ffe0(struct net_buf_simple *ad) {
    int found = 0;
    bt_data_parse(ad, adv_find_ffe0_cb, &found);
    return found;
}

static void on_scan(const bt_addr_le_t *addr, s8_t rssi, u8_t adv_type,
                    struct net_buf_simple *buf) {
    int match;
    (void)adv_type;
    if (s_state != ST_SCAN) return;

    if (s_have_target) {
        match = (bt_addr_le_cmp(addr, &s_target) == 0);
    } else {
        /* bench adoption: strongest nearby JK (FFE0 advertiser) */
        match = adv_has_ffe0(buf) && rssi > -75;
    }
    if (!match) return;

    bt_le_scan_stop();
    bt_addr_le_copy(&s_target, addr);
    s_have_target = 1;
    s_state = ST_CONNECTING;
    printf("[NZLC] target found rssi=%d, connecting\r\n", rssi);

    s_bms = bt_conn_create_le(addr, BT_LE_CONN_PARAM(
        24,    /* int_min 24*1.25 = 30 ms  */
        40,    /* int_max 40*1.25 = 50 ms  */
        2,     /* slave latency allowance  */
        500)); /* supervision 500*10 = 5 s */
    if (!s_bms) { printf("[NZLC] conn_create FAIL\r\n"); s_state = ST_SCAN; s_backoff_ms = 500; }
}

static void start_scan(void) {
    s_state = ST_SCAN;
    OBK_BLE_PeripheralAdv(1);   /* while searching, let the app reach config over BLE */
    if (bt_le_scan_start(BT_LE_SCAN_ACTIVE, on_scan) != 0) {
        printf("[NZLC] scan start FAIL\r\n");
        s_state = ST_IDLE;
    } else {
        printf("[NZLC] scanning for %s\r\n", s_have_target ? "adopted pack" : "any JK (bench)");
    }
}

/* ---- connection callbacks (routed here by obk_ble.c) ------------------- */
int OBK_BLE_Central_OwnsConn(struct bt_conn *c) { return (s_bms && c == s_bms); }

void OBK_BLE_Central_Connected(struct bt_conn *c, u8_t err) {
    if (err) {
        printf("[NZLC] connect err 0x%02x\r\n", err);
        if (s_bms) { bt_conn_unref(s_bms); s_bms = NULL; }
        s_state = ST_SCAN; s_backoff_ms = 1000;
        return;
    }
    printf("[NZLC] CONNECTED to BMS\r\n");
    OBK_BLE_PeripheralAdv(0);           /* single-link: stop app-facing adv while bridging */
    JK_SetBridgeLocked(s_target.a.val, 1);
    start_discovery(c);
}

void OBK_BLE_Central_Disconnected(struct bt_conn *c, u8_t reason) {
    printf("[NZLC] BMS DISCONNECTED 0x%02x\r\n", reason);
    if (s_bms) { bt_conn_unref(s_bms); s_bms = NULL; }
    s_ffe1_handle = 0; s_ffe1_ccc = 0; rx_reset();
    JK_SetBridgeLocked(s_target.a.val, 0);
    s_state = ST_SCAN;
    s_backoff_ms = 800;                 /* brief backoff, then re-scan */
}

/* ---- periodic driver (own task) ---------------------------------------- */
static void central_task(void *arg) {
    (void)arg;
    /* adopted target, if any */
    {
        unsigned char a[6];
        if (JK_GetBridgeTarget(a)) {
            s_target.type = BT_ADDR_LE_PUBLIC;   /* TODO(bench): some JK use random addr */
            memcpy(s_target.a.val, a, 6);
            s_have_target = 1;
        }
    }
    s_state = ST_SCAN;
    start_scan();

    for (;;) {
        vTaskDelay(100 / portTICK_PERIOD_MS);

        if (s_backoff_ms > 0) { s_backoff_ms -= 100; if (s_backoff_ms <= 0 && s_state==ST_SCAN) start_scan(); continue; }

        if (s_state == ST_RUN) {
            uint32_t t = now_ms();
            if (!s_sent_devinfo) { jk_write_cmd(0x97); s_sent_devinfo = 1; s_last_poll_ms = t; }
            else if (t - s_last_poll_ms >= POLL_PERIOD_MS) { jk_write_cmd(0x96); s_last_poll_ms = t; }
            /* stale guard: link alive but BMS stopped answering (e.g. rotating
               auth) -> drop + reconnect so we never serve stale-forever. */
            if (s_last_frame_ms && (t - s_last_frame_ms > STALE_MS)) {
                printf("[NZLC] no frames %ums -> reconnect\r\n", (unsigned)(t - s_last_frame_ms));
                if (s_bms) bt_conn_disconnect(s_bms, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
                s_last_frame_ms = 0;
            }
        }
    }
}

void OBK_BLE_Central_Start(void) {
    printf("[NZLC] BLE central bridge starting\r\n");
    xTaskCreate(central_task, "nzlc", 2048, NULL, 9, NULL);
}

#endif /* NZL_BLE_BRIDGE */
