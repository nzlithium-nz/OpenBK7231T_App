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
/* Is a phone/app currently holding the config (peripheral) BLE link? With
   CONFIG_BT_CONN=1 there is ONE connection slot shared by both roles, so we must
   not try to bring up the pack (central) link while the phone owns it. */
extern int  OBK_BLE_PeripheralConnected(void);

/* Internal stack API (defined in hci_core.c, not in a public header): force the LL
   Data Length Extension. Without DLE the BL602 controller delivers only tiny
   single-LL-PDU notifications (e.g. the JK module's 4-byte "AT\r\n" idle banner) and
   DROPS the pack's large 112-128 byte cell-info notifications - which is exactly the
   symptom (rxnotify<=1, rxbytes<=4, frames=0). Requesting 251 octets lets a whole
   128-byte notification arrive in one LL PDU. */
extern int bt_le_set_data_len(struct bt_conn *conn, uint16_t tx_octets, uint16_t tx_time);

#define JK_SVC_UUID  BT_UUID_DECLARE_16(0xFFE0)
#define JK_CHR_UUID  BT_UUID_DECLARE_16(0xFFE1)
#define JK_CCC_UUID  BT_UUID_DECLARE_16(0x2902)

/* Authoritative JK GATT handle map (from the S25 btsnoop, tshark-confirmed on the
   real capture): FFE0 primary service spans 0x000e-0x0013; FFE1 VALUE handle =
   0x0012 (writes 0x52 out, notifications 0x1b in); FFE1 CCC (0x2902) = 0x0013
   (write 01 00 to enable notify). GATT is open - NO SMP/pairing/encryption on these
   packs. Used as the fallback fast-path so we never depend on discover-by-UUID. */
#define JK_FFE1_VAL_HANDLE 0x0012
#define JK_FFE1_CCC_HANDLE 0x0013

/* report the built host ACL RX buffer length (confirms the pre_build -D override
   reached the stack build). -1 if the macro isn't in scope here. */
#ifdef CONFIG_BT_RX_BUF_LEN
#define NZL_RXBUFLEN CONFIG_BT_RX_BUF_LEN
#else
#define NZL_RXBUFLEN (-1)
#endif

#define JK_FRAME_LEN   300        /* JK02 frames are 300 bytes (bench-confirm)   */
#define RX_CAP         512        /* reassembly ring: >= one frame + a chunk     */
#define POLL_PERIOD_MS 1000       /* re-poll 0x96 at ~1 Hz, like the JK app      */
#define STALE_MS       5000       /* no frame this long -> treat link as stale   */
#define SETUP_TIMEOUT_MS 8000     /* connected but not RUN this long -> setup wedged */
#define NOFRAME_MS     30000      /* no frame EVER this long after connect -> give */
                                  /* up on THIS link and reconnect. The JK's MCU   */
                                  /* can take several seconds after a BLE connect  */
                                  /* to start streaming (the phone just WAITS);    */
                                  /* 6s was tearing the link down right before the */
                                  /* data would start. Be patient like the phone.  */

/* ---- state ------------------------------------------------------------- */
typedef enum { ST_IDLE, ST_SCAN, ST_CONNECTING, ST_DISCOVER, ST_SUBSCRIBE,
               ST_RUN } cstate_t;

static volatile cstate_t s_state = ST_IDLE;
static struct bt_conn   *s_bms   = NULL;          /* our link to the BMS        */
static bt_addr_le_t      s_target;                /* adopted pack address       */
static volatile int      s_have_target = 0;       /* set by HTTP-thread adopt   */
static volatile int      s_adopt_dirty = 0;       /* target changed -> reconnect */

static uint16_t s_ffe1_handle = 0;                /* FFE1 value handle          */
static uint16_t s_ffe1_ccc    = 0;                /* FFE1 CCC handle            */

static struct bt_gatt_discover_params  s_disc;
static struct bt_gatt_subscribe_params s_sub;
static struct bt_uuid_16 s_disc_uuid;             /* mutable uuid for discovery */

static uint8_t  s_rx[RX_CAP];
static int      s_rxlen = 0;

/* Decode hand-off: a reassembled frame is copied here on the BT RX thread and
   decoded in central_task. We must NOT call JK_OnBleFrame() (-> CHANNEL_Set, which
   can block on the MQTT/TCP locks) from the BT RX callback: its stack is tiny and
   holding BT locks while touching the TCP stack deadlocks/overflows and kills WiFi.
   Latest-wins single slot (the BMS streams ~4 Hz, central_task drains every 100 ms). */
static uint8_t      s_pend[JK_FRAME_LEN];
static volatile int s_pend_len   = 0;
static volatile int s_pend_ready = 0;
static uint32_t s_last_frame_ms = 0;
static volatile int s_got_frame = 0;      /* got >=1 JK frame on THIS connection */
static volatile unsigned s_nodata_cycles = 0; /* consecutive connects with no frame */
static uint32_t s_last_poll_ms  = 0;
static int      s_sent_devinfo  = 0;
static int      s_sent_cellinfo = 0;
static uint32_t s_run_ms        = 0;      /* when we entered ST_RUN (ESP32-style timing) */
static int      s_backoff_ms    = 0;

/* ---- app-triggered BMS discovery scan (over WiFi: /nzl/bmsscan) --------- */
/* scan modes: CONNECT = find the adopted target and link to it; LIST = collect
   nearby JK (FFE0) advertisers for the app's pick-a-pack list, no connect. */
#define SCAN_CONNECT 0
#define SCAN_LIST    1
typedef struct { bt_addr_le_t addr; char name[24]; int8_t rssi; } bms_hit_t;
#define MAX_HITS 8
static bms_hit_t    s_hits[MAX_HITS];
static volatile int s_nhits       = 0;
static volatile int s_scan_mode   = SCAN_CONNECT;
static volatile int s_scan_req    = 0;   /* app asked for a LIST scan   */
static volatile int s_scan_active = 0;   /* a LIST scan is in progress  */
static uint32_t     s_scan_until  = 0;

/* ---- link-stability counters (exposed at /nzl/id for the drop monitor) - */
static volatile unsigned s_connects = 0;   /* successful connects since boot */
static volatile unsigned s_drops    = 0;   /* disconnects since boot         */
static volatile unsigned s_frames   = 0;   /* JK frames received since boot  */
static volatile unsigned s_rxnotify = 0;   /* FFE1 notifications received     */
static volatile unsigned s_rxbytes  = 0;   /* total notify bytes received     */
static volatile unsigned s_last_reason = 0;/* HCI reason of the last disconnect */
static volatile unsigned s_last_uplen  = 0;/* seconds the last link stayed up   */
static uint32_t          s_connect_ms = 0; /* when the current link came up  */
/* GATT-setup diagnostics (exposed at /nzl/bmsdbg) */
static volatile unsigned s_writes  = 0;    /* 0x96/0x97 writes issued        */
static volatile int      s_write_rc = 0x7f;/* last write return code          */
static volatile int      s_sub_rc   = 0x7f;/* subscribe return code (0x7f=n/a)*/
static volatile unsigned s_mtu_val = 0;    /* negotiated ATT MTU after exchange */
static volatile int      s_mtu_err = -2;   /* -2=not started,-1=start failed,>=0=exchange cb err */
static uint8_t           s_rx0[20];        /* raw bytes of the FIRST notification  */
static volatile int      s_rx0len = 0;     /* its length (to inspect what pack sends) */
/* one-shot Write-WITH-Response probe: does the module ACK a write to FFE1? */
static volatile int      s_probe_sent = 0;
static volatile int      s_probe_rc   = 0x7f;  /* bt_gatt_write() return    */
static volatile int      s_probe_err  = 0x7f;  /* ATT err in the response cb (0=ACKed) */
static volatile unsigned s_probe_cnt  = 0;     /* responses received        */
static uint8_t           s_probebuf[20];
static struct bt_gatt_write_params s_wp;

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
    s_write_rc = bt_gatt_write_without_response(s_bms, s_ffe1_handle, c, sizeof(c), false);
    s_writes++;
}

/* ---- notification reassembly ------------------------------------------- */
/* JK streams FFE1 notifications; frames start with SOF 55 AA EB 90 and run
   JK_FRAME_LEN bytes. Accumulate, align to SOF, dispatch whole frames. */
static void rx_reset(void) { s_rxlen = 0; }

/* Length-agnostic: a JK frame runs from one SOF (55 AA EB 90) to the next, so we
   dispatch the bytes between two SOFs. Handles both the 300-byte JK02 format and
   the older shorter frames without assuming a fixed length. The final frame before
   a pause waits for the next SOF (JK streams ~1 Hz, so that's sub-second). */
static void rx_feed(const uint8_t *d, int n) {
    int i;
    if (n <= 0) return;
    s_rxbytes += (unsigned)n;
    if (s_rxlen + n > RX_CAP) s_rxlen = 0;          /* overflow: resync */
    if (s_rxlen + n > RX_CAP) return;
    memcpy(s_rx + s_rxlen, d, n);
    s_rxlen += n;

    for (;;) {
        int first = -1, second = -1;
        for (i = 0; i + 4 <= s_rxlen; i++) {
            if (s_rx[i]==0x55 && s_rx[i+1]==0xAA && s_rx[i+2]==0xEB && s_rx[i+3]==0x90) {
                if (first < 0) first = i; else { second = i; break; }
            }
        }
        if (first < 0) {                             /* no SOF yet: keep last 3 bytes */
            if (s_rxlen > 3) { memmove(s_rx, s_rx + s_rxlen - 3, 3); s_rxlen = 3; }
            return;
        }
        if (first > 0) {                             /* drop junk before the first SOF */
            memmove(s_rx, s_rx + first, s_rxlen - first); s_rxlen -= first;
            if (second >= 0) second -= first;
        }
        if (second < 0) return;                      /* need the next SOF to bound it */
        /* hand the whole frame [0, second) to central_task to decode - do NOT call
           JK_OnBleFrame() here on the BT RX thread (see s_pend note above). */
        {
            int L = second; if (L > (int)sizeof(s_pend)) L = (int)sizeof(s_pend);
            taskENTER_CRITICAL();
            memcpy(s_pend, s_rx, L); s_pend_len = L; s_pend_ready = 1;
            taskEXIT_CRITICAL();
        }
        s_frames++;
        s_got_frame = 1;
        s_nodata_cycles = 0;                          /* served data -> reset backoff */
        s_last_frame_ms = now_ms();
        memmove(s_rx, s_rx + second, s_rxlen - second);
        s_rxlen -= second;
    }
}

static u8_t on_notify(struct bt_conn *conn, struct bt_gatt_subscribe_params *params,
                      const void *data, u16_t length) {
    (void)conn; (void)params;
    /* NULL data is NOT only an unsubscribe. This BL602 SDK defines
       BFLB_BLE_PATCH_NOTIFY_WRITE_CCC_RSP (blestack .../port/include/config.h),
       so gatt_write_ccc_rsp() calls this cb once with data==NULL right after a
       SUCCESSFUL CCC subscribe write - as a "subscribe complete" signal that
       stock Zephyr never sends. The old code treated that as "unsubscribed" and
       zeroed s_sub.value_handle, which then made bt_gatt_notification()'s
       (handle != params->value_handle) test fail for EVERY real notification
       (0x12 != 0) -> all BMS data silently dropped (attN climbs, rxnotify=0,
       frames=0). Keep the subscription intact: never touch value_handle here,
       and stay subscribed (CONTINUE, not STOP). */
    if (!data) { return BT_GATT_ITER_CONTINUE; }
    s_rxnotify++;
    if (s_rx0len == 0 && length > 0) {               /* snapshot the first notification */
        int n = (int)length; if (n > (int)sizeof(s_rx0)) n = sizeof(s_rx0);
        memcpy(s_rx0, data, n); s_rx0len = n;
    }
    rx_feed((const uint8_t *)data, (int)length);
    return BT_GATT_ITER_CONTINUE;
}

/* ---- subscribe (used by both the discovered path and the fixed fallback) */
static void do_subscribe(struct bt_conn *conn) {
    /* clean struct each time: clears flags/node left over from a prior link */
    memset(&s_sub, 0, sizeof(s_sub));
    s_sub.notify       = on_notify;
    s_sub.value_handle = s_ffe1_handle;
    s_sub.ccc_handle   = s_ffe1_ccc;
    s_sub.value        = BT_GATT_CCC_NOTIFY;   /* writes 01 00 to the CCC handle */
    s_sub_rc = bt_gatt_subscribe(conn, &s_sub);
    if (s_sub_rc == 0) {
        s_state = ST_RUN;
        s_run_ms = now_ms();              /* RUN entry: times the ESP32-style 0x97/0x96 */
        s_sent_devinfo  = 0;
        s_sent_cellinfo = 0;
        s_last_poll_ms = 0;
        s_last_frame_ms = now_ms();       /* start the no-data / nudge timers now */
        printf("[NZLC] subscribed (val=0x%x ccc=0x%x) -> RUN\r\n", s_ffe1_handle, s_ffe1_ccc);
    } else {
        /* don't wedge: drop so the task re-scans and retries from scratch */
        printf("[NZLC] subscribe FAILED rc=%d -> reconnect\r\n", s_sub_rc);
        if (s_bms) bt_conn_disconnect(s_bms, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
    }
}

/* Fixed-handle fast path: skip discovery entirely and subscribe to the known JK
   FFE1 value/CCC handles. The link is already stable; this bypasses the flaky
   discover-by-UUID path the JK pack won't answer. */
static void subscribe_fixed(struct bt_conn *conn) {
    s_ffe1_handle = JK_FFE1_VAL_HANDLE;
    s_ffe1_ccc    = JK_FFE1_CCC_HANDLE;
    printf("[NZLC] fixed JK handles val=0x%x ccc=0x%x\r\n", s_ffe1_handle, s_ffe1_ccc);
    /* (The working ESP32 central does NOT write the Service-Changed CCC and streams
       fine, so we don't either - just subscribe FFE1 notify, like the ESP32.) */
    do_subscribe(conn);
}

/* ---- GATT discovery (FFE0 -> FFE1 -> CCC) ------------------------------ */
static u8_t on_discover(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                        struct bt_gatt_discover_params *params) {
    if (!attr) {
        /* a discovery phase ended. If we never reached RUN, discovery didn't yield
           a working FFE1 subscription -> use the known-good fixed JK handles instead
           of wedging in ST_DISCOVER forever. */
        if (s_state != ST_RUN) {
            printf("[NZLC] discover empty (ffe1=0x%x state=%d) -> fixed handles\r\n",
                   s_ffe1_handle, (int)s_state);
            subscribe_fixed(conn);
        }
        return BT_GATT_ITER_STOP;
    }

    if (params->type == BT_GATT_DISCOVER_PRIMARY) {
        /* discover-ALL primaries (uuid=NULL) and match FFE0 here in software - the
           phone does exactly this (Read By Group Type). discover-by-UUID would emit
           ATT Find By Type Value, which this JK pack does not answer. */
        struct bt_gatt_service_val *svc = (struct bt_gatt_service_val *)attr->user_data;
        if (bt_uuid_cmp(svc->uuid, JK_SVC_UUID) != 0)
            return BT_GATT_ITER_CONTINUE;          /* not FFE0: keep scanning primaries */
        /* found FFE0: now discover the FFE1 characteristic inside its range */
        s_disc_uuid.uuid.type = BT_UUID_TYPE_16;
        s_disc_uuid.val = 0xFFE1;
        s_disc.uuid = &s_disc_uuid.uuid;
        s_disc.start_handle = attr->handle + 1;
        s_disc.end_handle   = svc->end_handle;
        s_disc.type = BT_GATT_DISCOVER_CHARACTERISTIC;
        if (bt_gatt_discover(conn, &s_disc) != 0) subscribe_fixed(conn);
        return BT_GATT_ITER_STOP;
    }
    if (params->type == BT_GATT_DISCOVER_CHARACTERISTIC) {
        /* read the real value handle from the discovered characteristic (NOT
           bt_gatt_attr_value_handle, which can return the declaration handle). */
        struct bt_gatt_chrc *chrc = (struct bt_gatt_chrc *)attr->user_data;
        s_ffe1_handle = chrc->value_handle;
        /* now find the CCC descriptor just after the value */
        s_disc_uuid.uuid.type = BT_UUID_TYPE_16;
        s_disc_uuid.val = 0x2902;
        s_disc.uuid = &s_disc_uuid.uuid;
        s_disc.start_handle = s_ffe1_handle + 1;
        s_disc.end_handle   = 0xffff;
        s_disc.type = BT_GATT_DISCOVER_DESCRIPTOR;
        if (bt_gatt_discover(conn, &s_disc) != 0) subscribe_fixed(conn);
        return BT_GATT_ITER_STOP;
    }
    if (params->type == BT_GATT_DISCOVER_DESCRIPTOR) {
        s_ffe1_ccc = attr->handle;
        do_subscribe(conn);
        return BT_GATT_ITER_STOP;
    }
    return BT_GATT_ITER_STOP;
}

/* Write-WITH-Response probe completion: records whether the module ACKed our write
   to FFE1. err==0 => our writes DO reach the module's ATT (so no-data is module-side:
   it isn't forwarding/serving BMS data). err!=0 or never-fires => our write path/handle
   is the problem. Does NOT change the normal Write-Command polls. */
static void on_probe_rsp(struct bt_conn *conn, u8_t err, struct bt_gatt_write_params *params) {
    (void)conn; (void)params;
    s_probe_err = (int)err;
    s_probe_cnt++;
    printf("[NZLC] probe write-rsp err=%d\r\n", (int)err);
}

static void start_discovery(struct bt_conn *conn) {
    s_ffe1_handle = 0; s_ffe1_ccc = 0; rx_reset(); s_rx0len = 0; s_got_frame = 0;
    s_probe_sent = 0; s_probe_rc = 0x7f; s_probe_err = 0x7f;
    memset(&s_disc, 0, sizeof(s_disc));   /* clean _req etc. across reconnects */
    s_disc.uuid = NULL;                   /* discover ALL primaries, match FFE0 in cb */
    s_disc.func = on_discover;
    s_disc.start_handle = 0x0001;
    s_disc.end_handle   = 0xffff;
    s_disc.type = BT_GATT_DISCOVER_PRIMARY;
    s_state = ST_DISCOVER;
    if (bt_gatt_discover(conn, &s_disc) != 0) {
        printf("[NZLC] discover start FAIL -> fixed handles\r\n");
        subscribe_fixed(conn);            /* never wedge: fall straight back */
    }
}

/* ---- adv parse: capture FFE0 presence + advertised name --------------- */
typedef struct { int ffe0; char name[24]; } adv_info_t;
static bool adv_parse_cb(struct bt_data *d, void *user_data) {
    adv_info_t *ai = (adv_info_t *)user_data;
    if (d->type == BT_DATA_UUID16_ALL || d->type == BT_DATA_UUID16_SOME) {
        int i;
        for (i = 0; i + 1 < d->data_len; i += 2)
            if (d->data[i] == 0xE0 && d->data[i+1] == 0xFF) ai->ffe0 = 1;
    } else if (d->type == BT_DATA_NAME_COMPLETE || d->type == BT_DATA_NAME_SHORTENED) {
        int n = d->data_len; if (n > (int)sizeof(ai->name) - 1) n = sizeof(ai->name) - 1;
        if (n > 0) { memcpy(ai->name, d->data, n); ai->name[n] = 0; }
    }
    return true;   /* keep parsing remaining AD structures */
}

/* ---- scanning ---------------------------------------------------------- */
/* CONNECT mode: match the adopted MAC by its 6 address bytes (ignore type) and
   connect - the REAL address type is taken live from the matched advertiser, so
   we never have to guess/persist public-vs-random. LIST mode: collect unique JK
   (FFE0) advertisers with name+rssi for the app's pick-a-pack list, no connect. */
static void on_scan(const bt_addr_le_t *addr, s8_t rssi, u8_t adv_type,
                    struct net_buf_simple *buf) {
    adv_info_t ai;
    (void)adv_type;
    if (s_state != ST_SCAN && s_scan_mode != SCAN_LIST) return;

    memset(&ai, 0, sizeof(ai));
    bt_data_parse(buf, adv_parse_cb, &ai);
    if (!ai.ffe0) return;                       /* only JK BMS (FFE0 advertisers) */

    if (s_scan_mode == SCAN_LIST) {
        int i;
        for (i = 0; i < s_nhits; i++)
            if (memcmp(s_hits[i].addr.a.val, addr->a.val, 6) == 0) return;   /* dup */
        if (s_nhits < MAX_HITS) {
            bt_addr_le_copy(&s_hits[s_nhits].addr, addr);
            strncpy(s_hits[s_nhits].name, ai.name[0] ? ai.name : "JK BMS",
                    sizeof(s_hits[0].name) - 1);
            s_hits[s_nhits].name[sizeof(s_hits[0].name) - 1] = 0;
            s_hits[s_nhits].rssi = rssi;
            s_nhits++;
        }
        return;                                 /* never connect in list mode */
    }

    /* CONNECT: only the adopted target, matched by address bytes */
    if (!s_have_target || memcmp(addr->a.val, s_target.a.val, 6) != 0) return;
    bt_le_scan_stop();
    bt_addr_le_copy(&s_target, addr);           /* grab the live address TYPE too */
    s_state = ST_CONNECTING;
    printf("[NZLC] adopted pack found rssi=%d, connecting\r\n", rssi);
    /* Match the JK phone app's connection params (btsnoop-confirmed): 30 ms
       interval, peripheral latency 0, 1M PHY. The old non-zero "slave latency
       allowance" let the UART-bridge module skip connection events, and a cheap
       bridge chip won't pump its UART / enter transparent mode while skipping
       events -> it sat in AT/command mode and never forwarded our 0x96 (we only
       ever saw its "AT\r\n" banner). The phone uses latency 0, so we do too.
       SUPERVISION is the one param we DON'T copy from the phone: the phone's 5 s
       works on a clean phone radio, but this dongle shares ONE BL602 radio
       between BLE and WiFi, so a ~5 s burst of missed connection events (WiFi
       airtime, RF noise, pack MCU busy) trips the supervision timer and drops
       the link (HCI reason 0x08). 20 s rides out those transient stalls; the
       30 s no-frame watchdog (NOFRAME_MS) still bounds a genuinely dead peer. */
    s_bms = bt_conn_create_le(&s_target, BT_LE_CONN_PARAM(
        24,     /* int_min 24*1.25 = 30 ms (phone settles here)   */
        24,     /* int_max = 30 ms, pinned like the phone          */
        0,      /* peripheral latency 0 (phone uses 0 - the fix)   */
        2000)); /* supervision 2000*10 = 20 s (was 5 s: too tight) */
    if (!s_bms) { printf("[NZLC] conn_create FAIL\r\n"); s_state = ST_IDLE; s_backoff_ms = 500; }
}

static void start_connect_scan(void) {
    s_scan_mode = SCAN_CONNECT;
    s_state = ST_SCAN;
    OBK_BLE_PeripheralAdv(1);   /* while searching, the app can still reach config over BLE */
    if (bt_le_scan_start(BT_LE_SCAN_ACTIVE, on_scan) != 0) {
        printf("[NZLC] scan start FAIL\r\n"); s_state = ST_IDLE; s_backoff_ms = 1000;
    } else {
        printf("[NZLC] scanning for adopted pack\r\n");
    }
}

/* ---- connection callbacks (routed here by obk_ble.c) ------------------- */
int OBK_BLE_Central_OwnsConn(struct bt_conn *c) { return (s_bms && c == s_bms); }
/* True while we hold (or are setting up) the pack link. obk_ble.c uses this to avoid
   re-advertising the config service while we are bridging (single conn slot). */
int OBK_BLE_Central_IsLinked(void) { return s_bms != NULL; }

/* ATT MTU exchange: the JK streams ~300-byte cell-info frames and only answers in
   full once the MTU is raised (the phone negotiates 517). At the default MTU 23 the
   pack barely responds (observed: one 4-byte notify, then silence). Our ceiling
   BT_ATT_MTU=247 gives 244-byte notifications - plenty. Do the exchange first, then
   discover+subscribe in the callback. Discovery itself works at any MTU. */
static struct bt_gatt_exchange_params s_mtu;
static void on_mtu(struct bt_conn *conn, u8_t err, struct bt_gatt_exchange_params *params) {
    (void)params;
    s_mtu_err = (int)err;
    s_mtu_val = (unsigned)bt_gatt_get_mtu(conn);
    printf("[NZLC] MTU exchange %s mtu=%u\r\n", err ? "FAIL" : "ok", s_mtu_val);
    /* Skip GATT discovery entirely: on this JK pack the discover-all-primaries
       request is often never answered, wedging us in ST_DISCOVER with no callback
       and no timeout (that was the 6-hour freeze). We have the authoritative,
       btsnoop-confirmed handles (FFE1 val=0x12, CCC=0x13), so subscribe directly. */
    subscribe_fixed(conn);
}

void OBK_BLE_Central_Connected(struct bt_conn *c, u8_t err) {
    if (err) {
        printf("[NZLC] connect err 0x%02x\r\n", err);
        if (s_bms) { bt_conn_unref(s_bms); s_bms = NULL; }
        s_state = ST_IDLE; s_backoff_ms = 1000;
        return;
    }
    printf("[NZLC] CONNECTED to BMS\r\n");
    s_connects++;
    s_connect_ms = now_ms();
    /* per-connection resets (start_discovery used to do these; we now bypass it):
       each fresh link must start with a clean frame/probe/reassembly state. */
    s_got_frame = 0; s_probe_sent = 0; s_probe_rc = 0x7f; s_probe_err = 0x7f;
    s_ffe1_handle = 0; s_ffe1_ccc = 0; rx_reset(); s_rx0len = 0;
    OBK_BLE_PeripheralAdv(0);           /* single-link: stop app-facing adv while bridging */
    JK_SetBridgeLocked(s_target.a.val, 1);
    /* force LL Data Length Extension FIRST so the controller will accept the pack's
       128-byte notifications (without this they're silently dropped). 251 octets,
       2120us = max at 1M PHY. */
    bt_le_set_data_len(c, 251, 2120);
    /* raise the ATT MTU before touching GATT, then discover in on_mtu() */
    memset(&s_mtu, 0, sizeof(s_mtu));
    s_mtu.func = on_mtu;
    s_mtu_err = -2; s_mtu_val = (unsigned)bt_gatt_get_mtu(c);   /* pre-exchange MTU */
    if (bt_gatt_exchange_mtu(c, &s_mtu) != 0) {
        s_mtu_err = -1;
        printf("[NZLC] MTU exchange start FAIL -> subscribe anyway\r\n");
        subscribe_fixed(c);
    }
}

void OBK_BLE_Central_Disconnected(struct bt_conn *c, u8_t reason) {
    printf("[NZLC] BMS DISCONNECTED 0x%02x\r\n", reason);
    if (s_connect_ms) {                 /* count only a real link going down */
        s_drops++;
        s_last_reason = reason;
        s_last_uplen  = (now_ms() - s_connect_ms) / 1000;
    }
    s_connect_ms = 0;
    if (s_bms) { bt_conn_unref(s_bms); s_bms = NULL; }
    s_ffe1_handle = 0; s_ffe1_ccc = 0; rx_reset();
    s_pend_ready = 0;                   /* drop any undecoded frame from the dead link */
    JK_SetBridgeLocked(s_target.a.val, 0);
    s_state = ST_IDLE;
    /* Reconnect cadence scales with consecutive no-data cycles: a few FAST retries
       first (catch a transient stuck module, like the phone's recovering reconnect),
       then back WAY off so we (a) stop pointless churn and (b) FREE the pack's single
       BLE connection - so the user can run the phone test / the module can settle /
       a pack power cycle can take. A healthy or recovered link resets this to 0. */
    if (s_nodata_cycles == 0)      s_backoff_ms = 800;    /* normal / was serving    */
    else if (s_nodata_cycles < 4)  s_backoff_ms = 3000;   /* quick retries           */
    else if (s_nodata_cycles < 10) s_backoff_ms = 20000;  /* back off, free the pack */
    else                           s_backoff_ms = 60000;  /* stuck: ~1/min, pack free */
}

/* ---- app API (called from the HTTP thread in drv_jkbms.c) -------------- */
/* /nzl/bmsscan: (re)request a discovery scan; poll GetScanJson until scanning:0.
   Won't interrupt a scan already running. */
void OBK_BLE_Central_RequestScan(void) { if (!s_scan_active) s_scan_req = 1; }

/* Build {"scanning":N,"bms":[{"mac","name","rssi"},...]} (MAC is MSB-first).
   scanning:1 while a scan is pending or running, so the first poll reads correctly. */
int OBK_BLE_Central_GetScanJson(char *out, int cap) {
    int i, used;
    if (cap < 32) { if (cap > 0) out[0] = 0; return 0; }
    used = snprintf(out, cap, "{\"scanning\":%d,\"bms\":[", (s_scan_active || s_scan_req) ? 1 : 0);
    for (i = 0; i < s_nhits; i++) {
        const unsigned char *v = s_hits[i].addr.a.val;
        int rem = cap - used - 2;
        int w;
        if (rem < 80) break;
        w = snprintf(out + used, rem,
                     "%s{\"mac\":\"%02X:%02X:%02X:%02X:%02X:%02X\",\"name\":\"%s\",\"rssi\":%d}",
                     i ? "," : "", v[5], v[4], v[3], v[2], v[1], v[0],
                     s_hits[i].name, s_hits[i].rssi);
        if (w < 0 || w >= rem) break;
        used += w;
    }
    used += snprintf(out + used, cap - used, "]}");
    return used;
}

/* /nzl/bmsadopt: val6 is the target MAC in address (LSB-first) byte order. */
void OBK_BLE_Central_Adopt(const unsigned char val6[6]) {
    memcpy(s_target.a.val, val6, 6);
    s_target.type = BT_ADDR_LE_PUBLIC;  /* real type recovered live on scan match */
    s_have_target = 1;
    s_adopt_dirty = 1;                  /* task: drop any link + reconnect to this */
    printf("[NZLC] adopt %02X:%02X:%02X:%02X:%02X:%02X\r\n",
           val6[5], val6[4], val6[3], val6[2], val6[1], val6[0]);
}

void OBK_BLE_Central_Forget(void) {
    s_have_target = 0;
    s_adopt_dirty = 1;
    printf("[NZLC] target forgotten\r\n");
}

/* ---- periodic driver (own task) ---------------------------------------- */
static void central_task(void *arg) {
    (void)arg;
    /* adopted target persisted from a previous session, if any */
    {
        unsigned char a[6];
        if (JK_GetBridgeTarget(a)) { memcpy(s_target.a.val, a, 6); s_have_target = 1; }
    }
    s_state = ST_IDLE;
    (void)start_discovery;   /* kept for packs that need UUID discovery; the JK pack
                                uses the fixed-handle path, so this stays referenced */
    (void)on_probe_rsp; (void)s_wp; (void)s_probebuf; (void)s_probe_sent;
    (void)POLL_PERIOD_MS; (void)STALE_MS;   /* probe/poll path retired (ESP32-style now) */

    for (;;) {
        uint32_t t;
        vTaskDelay(100 / portTICK_PERIOD_MS);
        t = now_ms();

        /* (0) decode any frame the BT RX thread handed over. Done HERE, not in
           on_notify(): JK_OnBleFrame -> CHANNEL_Set can block on MQTT/TCP locks,
           which must never happen on the BT RX callback's tiny stack. */
        if (s_pend_ready){
            static uint8_t decbuf[JK_FRAME_LEN]; int L;
            taskENTER_CRITICAL();
            L = s_pend_len; if (L > 0) memcpy(decbuf, s_pend, L); s_pend_ready = 0;
            taskEXIT_CRITICAL();
            if (L > 0) JK_OnBleFrame(decbuf, L);
        }

        /* (1) a discovery (LIST) scan is running: let it collect until the window ends */
        if (s_scan_active) {
            if (t >= s_scan_until) {
                bt_le_scan_stop();
                s_scan_active = 0; s_scan_mode = SCAN_CONNECT;
                s_state = ST_IDLE; s_backoff_ms = 300;   /* then resume connecting */
                printf("[NZLC] discovery scan done, %d found\r\n", s_nhits);
            }
            continue;
        }

        /* (2) app asked for a discovery scan: drop any BMS link first, then scan */
        if (s_scan_req) {
            if (s_bms) { bt_conn_disconnect(s_bms, BT_HCI_ERR_REMOTE_USER_TERM_CONN); s_backoff_ms = 600; continue; }
            if (s_state == ST_SCAN) bt_le_scan_stop();
            s_scan_req = 0; s_nhits = 0; s_scan_mode = SCAN_LIST; s_scan_active = 1;
            s_scan_until = t + 4000;
            OBK_BLE_PeripheralAdv(1);
            if (bt_le_scan_start(BT_LE_SCAN_ACTIVE, on_scan) != 0) { s_scan_active = 0; printf("[NZLC] list scan FAIL\r\n"); }
            else printf("[NZLC] discovery scan started\r\n");
            continue;
        }

        /* (3) target changed (adopt/forget): drop the current link so we re-aim */
        if (s_adopt_dirty) {
            s_adopt_dirty = 0;
            if (s_bms) { bt_conn_disconnect(s_bms, BT_HCI_ERR_REMOTE_USER_TERM_CONN); }
            if (s_state == ST_SCAN) { bt_le_scan_stop(); s_state = ST_IDLE; }
            s_backoff_ms = 400;
            continue;
        }

        /* (4) backoff between attempts */
        if (s_backoff_ms > 0) { s_backoff_ms -= 100; continue; }

        /* (4b) GATT-SETUP watchdog: we have a link but never reached RUN (MTU or
           subscribe wedged). This is the failure class that froze the dongle for
           hours - nothing used to watch for it. Drop the link so we reconnect
           fresh rather than sitting here forever. */
        if (s_bms && s_connect_ms && s_state != ST_RUN && s_state != ST_SCAN &&
            (t - s_connect_ms > SETUP_TIMEOUT_MS)) {
            printf("[NZLC] setup stuck %ums (state=%d) -> reconnect\r\n",
                   (unsigned)(t - s_connect_ms), (int)s_state);
            s_nodata_cycles++;
            bt_conn_disconnect(s_bms, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
            continue;
        }

        /* (5) RUN: poll the pack + stale guard */
        if (s_state == ST_RUN) {
            /* Mirror the proven ESP32 (nzl_bmslink) EXACTLY: after subscribe wait
               ~300ms, send ONE 0x97 (device info), ~800ms later send ONE 0x96 - then
               the BMS streams cell-info by itself. NO Write-Request probe (the ESP32
               never issues one; a confirmed write may have poisoned this simple
               UART-bridge module so it never entered pass-through), and NO 1Hz
               hammering. Only nudge 0x96 if the stream goes quiet, like the ESP32. */
            if (!s_sent_devinfo) {
                if (t - s_run_ms >= 300) { jk_write_cmd(0x97); s_sent_devinfo = 1; s_last_poll_ms = t; }
            } else if (!s_sent_cellinfo) {
                if (t - s_last_poll_ms >= 800) { jk_write_cmd(0x96); s_sent_cellinfo = 1; s_last_poll_ms = t; }
            } else if ((t - s_last_frame_ms > 5000) && (t - s_last_poll_ms > 3000)) {
                jk_write_cmd(0x96); s_last_poll_ms = t;   /* stream quiet: nudge once */
            }
            /* Single ESP32-style rule: no data for NOFRAME_MS -> drop + reconnect.
               s_last_frame_ms starts at RUN entry, so this covers both "never served"
               (patient ~30s, then a fresh link) and "served then stopped". */
            if (t - s_last_frame_ms > NOFRAME_MS) {
                if (!s_got_frame) s_nodata_cycles++;   /* never served -> let backoff grow */
                printf("[NZLC] no data %ums (gotframe=%d) -> reconnect\r\n",
                       (unsigned)(t - s_last_frame_ms), s_got_frame);
                if (s_bms) bt_conn_disconnect(s_bms, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
                continue;
            }
            continue;
        }

        /* (6) idle: if a pack is adopted and we have no link, (re)scan to connect;
           otherwise sit in setup mode advertising for the app over BLE. */
        if (s_have_target && !s_bms && s_state == ST_IDLE && !OBK_BLE_PeripheralConnected()) {
            start_connect_scan();       /* defer while a phone holds the 1 conn slot */
        } else if (!s_have_target && s_state == ST_IDLE) {
            OBK_BLE_PeripheralAdv(1);   /* no pack yet: stay reachable for setup */
        }
    }
}

/* Link-stability snapshot for /nzl/id (the drop monitor reads these). up_s is the
   current link's uptime in seconds (0 when down). */
void OBK_BLE_Central_Stats(unsigned *connects, unsigned *drops, unsigned *frames, unsigned *up_s,
                           unsigned *rxnotify, unsigned *rxbytes, unsigned *last_reason, unsigned *last_uplen) {
    if (connects) *connects = s_connects;
    if (drops)    *drops    = s_drops;
    if (frames)   *frames   = s_frames;
    if (up_s)     *up_s     = (s_bms && s_connect_ms) ? (now_ms() - s_connect_ms) / 1000 : 0;
    if (rxnotify) *rxnotify = s_rxnotify;
    if (rxbytes)  *rxbytes  = s_rxbytes;
    if (last_reason) *last_reason = s_last_reason;
    if (last_uplen)  *last_uplen  = s_last_uplen;
}

/* GATT-setup diagnostics for /nzl/bmsdbg (pinpoints a no-data link). */
int OBK_BLE_Central_Dbg(char *out, int cap) {
    /* RX-path diagnostics defined in the blestack (conn.c / att.c) */
    extern volatile unsigned g_nzl_acl_calls, g_nzl_acl_start, g_nzl_acl_start_done,
        g_nzl_acl_cont, g_nzl_acl_asm, g_nzl_acl_l2,
        g_nzl_e_first, g_nzl_e_cont, g_nzl_e_ovf, g_nzl_e_nsp, g_nzl_e_flags, g_nzl_e_lenmis;
    extern volatile unsigned short g_nzl_last_start_len, g_nzl_last_hdrlen;
    extern volatile unsigned g_nzl_att_notify;
    extern volatile unsigned short g_nzl_att_handle, g_nzl_att_len;
    char hex[48]; int i, p = 0;
    int ccw = s_bms ? (int)atomic_test_bit(s_sub.flags, BT_GATT_SUBSCRIBE_FLAG_WRITE_PENDING) : -1;
    for (i = 0; i < s_rx0len && p + 3 < (int)sizeof(hex); i++)
        p += snprintf(hex + p, sizeof(hex) - p, "%02x", s_rx0[i]);
    hex[p] = 0;
    p = snprintf(out, cap,
        "{\"state\":%d,\"ffe1\":%u,\"ccc\":%u,\"subRc\":%d,\"ccW\":%d,\"writes\":%u,\"writeRc\":%d,"
        "\"mtu\":%u,\"mtuErr\":%d,\"rxbuf\":%d,\"probeRc\":%d,\"probeErr\":%d,\"probeCnt\":%u,\"rx0\":\"%s\","
        "\"nodata\":%u,\"rxnotify\":%u,\"rxbytes\":%u,\"frames\":%u,\"connects\":%u,\"drops\":%u,\"linked\":%s",
        (int)s_state, s_ffe1_handle, s_ffe1_ccc, s_sub_rc, ccw, s_writes, s_write_rc,
        s_mtu_val, s_mtu_err, NZL_RXBUFLEN, s_probe_rc, s_probe_err, s_probe_cnt, hex,
        s_nodata_cycles, s_rxnotify, s_rxbytes, s_frames, s_connects, s_drops, s_bms ? "true" : "false");
    if (p < 0) p = 0;
    if (p < cap)
        p += snprintf(out + p, cap - p,
            ",\"aclC\":%u,\"aclS\":%u,\"aclSd\":%u,\"aclK\":%u,\"asm\":%u,\"l2\":%u,"
            "\"eF\":%u,\"eK\":%u,\"eOvf\":%u,\"eNsp\":%u,\"eFlg\":%u,\"eLen\":%u,"
            "\"sLen\":%u,\"hLen\":%u,\"attN\":%u,\"attH\":%u,\"attL\":%u}",
            g_nzl_acl_calls, g_nzl_acl_start, g_nzl_acl_start_done, g_nzl_acl_cont,
            g_nzl_acl_asm, g_nzl_acl_l2, g_nzl_e_first, g_nzl_e_cont, g_nzl_e_ovf,
            g_nzl_e_nsp, g_nzl_e_flags, g_nzl_e_lenmis,
            (unsigned)g_nzl_last_start_len, (unsigned)g_nzl_last_hdrlen,
            g_nzl_att_notify, (unsigned)g_nzl_att_handle, (unsigned)g_nzl_att_len);
    return p;
}

void OBK_BLE_Central_Start(void) {
    printf("[NZLC] BLE central bridge starting\r\n");
    /* 4096 (was 2048): central_task now runs the JK frame decode + CHANNEL_Set
       fan-out that used to run on the BT RX thread, so it needs more headroom. */
    xTaskCreate(central_task, "nzlc", 4096, NULL, 9, NULL);
}

#endif /* NZL_BLE_BRIDGE */
