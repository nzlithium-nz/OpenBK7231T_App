/*
 * NZ Lithium - BL602 BLE peripheral for the JK BMS WiFi/BLE gateway dongle.
 *
 * Phase 3: CLONE THE JK BMS BLE GATT. The dongle advertises service FFE0 with
 * characteristic FFE1 (notify + write), exactly like a real JK BMS, so the
 * NZ Lithium app connects to the dongle over BLE "thinking it's the BMS" - no
 * app changes, just much better range than the JK's internal radio.
 *
 * The dongle reads the BMS over its wired P4 port as MODBUS RTU (drv_jkbms.c),
 * NOT the AA55 BLE protocol. So this is a TRANSLATION, not a byte-pipe: when the
 * app writes the JK 0x96 "cell info" command to FFE1, we build the 300-byte JK02
 * response frame from the live Modbus snapshot (JK_BuildBleCellInfoFrame) and
 * notify it back in MTU-sized chunks; the app reassembles + decodes it with its
 * existing JK BLE parser (nzlithium_app lib/services/bms_protocol.dart).
 *
 * Pure peripheral/broadcaster: never scans, never a central. Data source is the
 * TTL/Modbus feed, pushed out over BLE (and, separately, WiFi). See
 * platforms/BL602/pre_build.sh for how this splices into bl602_sharedApp, and
 * the memory notes project_daly_bl602_ble / project_nzl_gateway_product.
 *
 * Phase 3b TODO: translate the app's MOS-control writes (0x1D/0x1E/0x6B) into
 * Modbus writes; answer 0x97 (device info, type 0x03) with model/name.
 */

#include <stdint.h>
#include <string.h>
#include <stdio.h>

#include <FreeRTOS.h>
#include <task.h>

#include "bluetooth.h"
#include "hci_driver.h"
#include "ble_lib_api.h"
#include "conn.h"
#include "gatt.h"
#include "uuid.h"

#if defined(NZL_BLE_BRIDGE)
/* BLE-central bridge (platforms/BL602/obk_ble_central.c): the central holds a
   link to the BMS. bt_conn_cb fires for both roles, so we route a conn that the
   central owns to it instead of treating it as the app connecting. */
extern void OBK_BLE_Central_Start(void);
extern int  OBK_BLE_Central_OwnsConn(struct bt_conn *c);
extern void OBK_BLE_Central_Connected(struct bt_conn *c, u8_t err);
extern void OBK_BLE_Central_Disconnected(struct bt_conn *c, u8_t reason);
extern int  OBK_BLE_Central_IsLinked(void);   /* pack (central) link up? */
#endif

#ifndef ARRAY_SIZE
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#endif

/* Build the 300-byte JK02 cell-info frame from the live Modbus snapshot. */
extern int JK_BuildBleCellInfoFrame(unsigned char *f /* [300] */);

/* Wi-Fi AP scan for A106 - implemented in src/hal/bl602/hal_wifi_bl602.c.
   Keep nzl_ap_t byte-identical to the copy there. */
typedef struct { char ssid[33]; int rssi; } nzl_ap_t;
extern int NZL_WifiScan(nzl_ap_t *out, int maxn);

/* JK BMS GATT: 16-bit service FFE0, characteristic FFE1 (notify + write). */
#define JK_SVC  BT_UUID_DECLARE_16(0xFFE0)
#define JK_CHR  BT_UUID_DECLARE_16(0xFFE1)

#define JK_FRAME_LEN 300

static struct bt_conn *s_conn = NULL;
static volatile bool s_notify_en = false;
static volatile bool s_stream = false;   /* app sent 0x96 -> stream cell-info ~1Hz, like a real JK */
/* Name MUST contain "nzlfp" (case-insensitive): the NZ Lithium app's scan
   screen filters BLE results on platformName.contains('nzlfp') - see
   nzlithium_app lib/screens/scan_screen.dart. Else the dongle is hidden. */
static char s_name[24] = "NzLfp-BMS";
static uint8_t s_frame[JK_FRAME_LEN];
static uint8_t s_stream_frame[JK_FRAME_LEN];  /* separate buffer for the 1Hz stream task (no race with s_frame) */

/* NZ Lithium config service (A100) state - declared up here so the connect/
   disconnect callbacks (defined above the service block) can reset them. */
static volatile bool s_cfg_authed = false;
static int  s_auth_fails  = 0;        /* global, until power-cycle */
static bool s_auth_locked = false;
static volatile bool s_stat_notify = false;
static char s_stat_buf[256];
static char s_stat_last[256];
static volatile bool s_ble_ready = false;
static volatile bool s_scan_req = false;      /* A106: a scan was requested */
static volatile bool s_scan_notify = false;   /* A106: app subscribed to results */
static char s_scan_json[1600] = "[]";         /* A106 READ value: last scan as a JSON array */

static void nzl_ccc_changed(const struct bt_gatt_attr *attr, u16_t value)
{
    s_notify_en = (value == BT_GATT_CCC_NOTIFY);
    if (!s_notify_en) s_stream = false;   /* stop streaming if the app unsubscribes */
    printf("[NZLBLE] notify %s\r\n", s_notify_en ? "ON" : "OFF");
}

static void nzl_send_frame(const uint8_t *f, int len);   /* defined after nzl_attrs */

/* App writes land here: a 20-byte JK command (AA 55 90 EB <cmd> ...). */
static int nzl_on_write(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                        const void *buf, u16_t len, u16_t offset, u8_t flags)
{
    const uint8_t *b = (const uint8_t *)buf;
    if (len >= 5 && b[0]==0xAA && b[1]==0x55 && b[2]==0x90 && b[3]==0xEB) {
        uint8_t cmd = b[4];
        if (cmd == 0x96) {                 /* cell info -> START STREAMING */
            /* A real JK BMS STREAMS cell-info ~1Hz after this one request - it does
               NOT wait to be re-asked. We just flag streaming on; cfg_status_task
               pushes a fresh frame every second. We deliberately do NOT also send
               from here, so there is exactly ONE notify source - two senders could
               interleave chunks and corrupt the app's 300-byte reassembly. First
               frame arrives within <=1s. This is the fix for the ~9s app refresh
               (current reading stuck at 0A between the app's slow re-polls). */
            s_stream = true;
        } else {
            /* 0x97 device info + MOS writes (0x1D/0x1E/0x6B): Phase 3b */
            printf("[NZLBLE] cmd 0x%02x (unhandled yet)\r\n", cmd);
        }
    }
    return len;
}

static struct bt_gatt_attr nzl_attrs[] = {
    BT_GATT_PRIMARY_SERVICE(JK_SVC),
    BT_GATT_CHARACTERISTIC(JK_CHR,
                           BT_GATT_CHRC_NOTIFY | BT_GATT_CHRC_WRITE | BT_GATT_CHRC_WRITE_WITHOUT_RESP,
                           BT_GATT_PERM_READ | BT_GATT_PERM_WRITE,
                           NULL, nzl_on_write, NULL),
    BT_GATT_CCC(nzl_ccc_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
};
static struct bt_gatt_service nzl_svc = BT_GATT_SERVICE(nzl_attrs);

/* Send a JK response frame as FFE1 notifications, chunked to the negotiated MTU.
   The app accumulates chunks into a 300-byte buffer and decodes on completion.
   Notify is sent on the characteristic value attr (index 1 in this stack). */
static void nzl_send_frame(const uint8_t *f, int len)
{
    int mtu, chunk, off, guard;
    if (!s_conn || !s_notify_en) return;
    mtu = bt_gatt_get_mtu(s_conn);
    chunk = (mtu > 3) ? (mtu - 3) : 20;
    if (chunk > 247) chunk = 247;
    off = 0; guard = 0;
    while (off < len && guard < 400) {
        int n = len - off; if (n > chunk) n = chunk;
        int err = bt_gatt_notify(s_conn, &nzl_attrs[1], f + off, n);
        if (err) { vTaskDelay(3); guard++; continue; }   /* tx buffers full: yield + retry */
        off += n;
    }
    printf("[NZLBLE] sent %d/%d bytes (mtu %d)\r\n", off, len, mtu);
}

/* Advertise flags + the FFE0 service UUID so the app discovers us as a JK BMS. */
static const struct bt_data nzl_ad[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
    BT_DATA_BYTES(BT_DATA_UUID16_ALL, 0xE0, 0xFF),   /* FFE0, little-endian */
};

static int s_adv_on = 0;   /* tracks our advertising state (idempotent control) */
static void nzl_adv_start(void)
{
    int err = bt_le_adv_start(BT_LE_ADV_CONN_NAME, nzl_ad, ARRAY_SIZE(nzl_ad), NULL, 0);
    s_adv_on = 1;
    printf("[NZLBLE] advertising as '%s' svc FFE0 (start err %d)\r\n", s_name, err);
}

#if defined(NZL_BLE_BRIDGE)
/* Called (possibly often) by the central module to pause app-facing advertising
   while a central link to the BMS is up (single-BLE-link Mode A), and resume it
   while searching. Idempotent; never touches an active app (peripheral) connection. */
void OBK_BLE_PeripheralAdv(int on)
{
    if (!s_ble_ready) return;
    if (on) { if (!s_conn && !s_adv_on) nzl_adv_start(); }
    else    { if (s_adv_on) { bt_le_adv_stop(); s_adv_on = 0; } }
}

/* Does a phone/app currently hold the config (peripheral) link? The central uses
   this to not fight for the single conn slot while the phone is connected. */
int OBK_BLE_PeripheralConnected(void) { return s_conn != NULL; }
#endif

/* Live-update the advertised BLE name (drv_jkbms enforces the NzLfp prefix before
   calling this, so a rename can never hide the dongle from the app). */
void OBK_BLE_SetName(const char *name)
{
    if (!name || !name[0] || !s_ble_ready) return;
    strncpy(s_name, name, sizeof(s_name) - 1);
    s_name[sizeof(s_name) - 1] = 0;
    bt_set_name(s_name);
    if (!s_conn) {                 /* re-advertise so the new name shows immediately */
        bt_le_adv_stop();
        nzl_adv_start();
    }
    printf("[NZLBLE] name set to '%s'\r\n", s_name);
}

static void nzl_connected(struct bt_conn *conn, u8_t err)
{
#if defined(NZL_BLE_BRIDGE)
    if (OBK_BLE_Central_OwnsConn(conn)) { OBK_BLE_Central_Connected(conn, err); return; }
#endif
    if (err) { printf("[NZLBLE] connect failed (0x%02x)\r\n", err); return; }
    s_conn = conn;
    s_adv_on = 0;                  /* connectable adv stops on connect */
    s_cfg_authed = false;          /* re-auth required per connection */
    s_stat_notify = false;
    s_stat_last[0] = 0;
    printf("[NZLBLE] CONNECTED\r\n");
}

static void nzl_disconnected(struct bt_conn *conn, u8_t reason)
{
#if defined(NZL_BLE_BRIDGE)
    if (OBK_BLE_Central_OwnsConn(conn)) { OBK_BLE_Central_Disconnected(conn, reason); return; }
#endif
    printf("[NZLBLE] DISCONNECTED (0x%02x)\r\n", reason);
    s_conn = NULL;
    s_notify_en = false;
    s_stream = false;
    s_cfg_authed = false;
    s_stat_notify = false;
    s_scan_req = false;
    s_scan_notify = false;
    strcpy(s_scan_json, "[]");
#if defined(NZL_BLE_BRIDGE)
    /* If we are bridging a pack (single conn slot), do NOT re-advertise the config
       service here - that would invite the phone back onto the one slot and drop the
       pack link. central_task resumes advertising (OBK_BLE_PeripheralAdv) when idle. */
    if (OBK_BLE_Central_IsLinked()) return;
#endif
    nzl_adv_start();
}

static struct bt_conn_cb nzl_conn_cb = {
    .connected = nzl_connected,
    .disconnected = nzl_disconnected,
};

/* ===================================================================
 * NZ Lithium BLE CONFIG service (A100): set WiFi / forget / status over
 * BLE, gated by the per-device provisioning password (A101 auth char).
 * Config logic lives in drv_jkbms.c (externs below); this is GATT plumbing.
 * See dongle_ble_provisioning_contract_for_app.md.
 * =================================================================== */
extern int  JK_BleCheckPass(const char *pw);
extern void JK_BleApplyWifiJson(const char *json);
extern void JK_BleForgetWifi(void);
extern void JK_BleSetNameJson(const char *json);
extern int  JK_BleBuildStatus(char *out, int cap, int authed);
extern void JK_BleDirectAP(int on);
extern void JK_EnsureProvisioned(void);

#define NZLCFG_SVC  BT_UUID_DECLARE_128(BT_UUID_128_ENCODE(0x0000A100,0x1212,0xEFDE,0x1523,0x785FEABCD123))
#define NZLCFG_AUTH BT_UUID_DECLARE_128(BT_UUID_128_ENCODE(0x0000A101,0x1212,0xEFDE,0x1523,0x785FEABCD123))
#define NZLCFG_STAT BT_UUID_DECLARE_128(BT_UUID_128_ENCODE(0x0000A102,0x1212,0xEFDE,0x1523,0x785FEABCD123))
#define NZLCFG_SETW BT_UUID_DECLARE_128(BT_UUID_128_ENCODE(0x0000A103,0x1212,0xEFDE,0x1523,0x785FEABCD123))
#define NZLCFG_FORG BT_UUID_DECLARE_128(BT_UUID_128_ENCODE(0x0000A104,0x1212,0xEFDE,0x1523,0x785FEABCD123))
#define NZLCFG_NAME BT_UUID_DECLARE_128(BT_UUID_128_ENCODE(0x0000A105,0x1212,0xEFDE,0x1523,0x785FEABCD123))
#define NZLCFG_SCAN BT_UUID_DECLARE_128(BT_UUID_128_ENCODE(0x0000A106,0x1212,0xEFDE,0x1523,0x785FEABCD123))
#define NZLCFG_DAP  BT_UUID_DECLARE_128(BT_UUID_128_ENCODE(0x0000A107,0x1212,0xEFDE,0x1523,0x785FEABCD123))

/* config-service state (s_cfg_authed, s_auth_fails, s_auth_locked, s_stat_notify,
   s_stat_buf, s_stat_last) is declared near the top of this file. */

static ssize_t cfg_stat_read(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                             void *buf, u16_t len, u16_t offset)
{
    int n = JK_BleBuildStatus(s_stat_buf, sizeof(s_stat_buf), s_cfg_authed);
    if (n < 0) n = 0;
    return bt_gatt_attr_read(conn, attr, buf, len, offset, s_stat_buf, n);
}

static void cfg_stat_ccc(const struct bt_gatt_attr *attr, u16_t value)
{
    s_stat_notify = (value == BT_GATT_CCC_NOTIFY);
}

/* A101: app writes the per-device provisioning code to unlock config. */
static int cfg_auth_write(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                          const void *buf, u16_t len, u16_t offset, u8_t flags)
{
    char pw[40];
    int n = (len < (u16_t)(sizeof(pw) - 1)) ? len : (int)sizeof(pw) - 1;
    if (s_auth_locked) { printf("[NZLCFG] auth locked\r\n"); return len; }
    memcpy(pw, buf, n); pw[n] = 0;
    if (JK_BleCheckPass(pw)) {
        s_cfg_authed = true; s_auth_fails = 0;
        printf("[NZLCFG] auth OK\r\n");
    } else {
        s_auth_fails++;
        printf("[NZLCFG] auth FAIL %d/5\r\n", s_auth_fails);
        if (s_auth_fails >= 5) { s_auth_locked = true; printf("[NZLCFG] LOCKED (power-cycle)\r\n"); }
    }
    return len;
}

/* A103: set WiFi - JSON {"ssid":"..","password":".."} (auth required). */
static int cfg_setw_write(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                          const void *buf, u16_t len, u16_t offset, u8_t flags)
{
    char j[176];
    int n;
    if (!s_cfg_authed) { printf("[NZLCFG] setwifi: not authed\r\n"); return len; }
    n = (len < (u16_t)(sizeof(j) - 1)) ? len : (int)sizeof(j) - 1;
    memcpy(j, buf, n); j[n] = 0;
    printf("[NZLCFG] setwifi\r\n");
    JK_BleApplyWifiJson(j);
    return len;
}

/* A104: forget WiFi (auth required). */
static int cfg_forg_write(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                          const void *buf, u16_t len, u16_t offset, u8_t flags)
{
    if (!s_cfg_authed) { return len; }
    printf("[NZLCFG] forget wifi\r\n");
    JK_BleForgetWifi();
    return len;
}

/* A105: set name - JSON {"name":".."} (auth required). */
static int cfg_name_write(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                          const void *buf, u16_t len, u16_t offset, u8_t flags)
{
    char j[72];
    int n;
    if (!s_cfg_authed) { return len; }
    n = (len < (u16_t)(sizeof(j) - 1)) ? len : (int)sizeof(j) - 1;
    memcpy(j, buf, n); j[n] = 0;
    JK_BleSetNameJson(j);
    return len;
}

/* A106: write any byte -> trigger a Wi-Fi scan. Results stream back as notifies
   on this same characteristic (the blocking scan runs in cfg_scan_task, NOT in
   this callback). No auth required - it only lists nearby SSIDs for the setup UI. */
static int cfg_scan_write(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                          const void *buf, u16_t len, u16_t offset, u8_t flags)
{
    (void)conn; (void)attr; (void)buf; (void)offset; (void)flags;
    s_scan_req = true;
    strcpy(s_scan_json, "{\"scanning\":1}");   /* READ returns this until the scan finishes */
    return len;
}
/* A106 READ: returns {"scanning":1} while a scan is in progress, then the result
   as a JSON array [{"ssid":"..","rssi":..},..]. Long-read capable (offset). */
static ssize_t cfg_scan_read(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                             void *buf, u16_t len, u16_t offset)
{
    /* If the app READs with no result yet (empty "[]") and no scan pending, kick
       one off so a read-only client still works: this read returns {"scanning":1},
       the next read returns the array. offset>0 is a continuation of a long read -
       never re-trigger mid-read. */
    if (offset == 0 && !s_scan_req &&
        s_scan_json[0] == '[' && s_scan_json[1] == ']') {
        s_scan_req = true;
        strcpy(s_scan_json, "{\"scanning\":1}");
    }
    return bt_gatt_attr_read(conn, attr, buf, len, offset, s_scan_json, strlen(s_scan_json));
}
static void cfg_scan_ccc(const struct bt_gatt_attr *attr, u16_t value)
{
    (void)attr;
    s_scan_notify = (value == BT_GATT_CCC_NOTIFY);
}

/* A107 "direct to phone": write "1" -> WPA2 SoftAP (NZLFP-<MAC4>, key = device
   code; reboots into a clean WPA2 SoftAP); write "0" -> reboot back to STA.
   Write "1" needs auth; write "0" does not. Read A102 for ap_ssid / ap_ip / mode. */
static int cfg_dap_write(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                         const void *buf, u16_t len, u16_t offset, u8_t flags)
{
    (void)conn; (void)attr; (void)offset; (void)flags;
    const uint8_t *b = (const uint8_t *)buf;
    int on = (len >= 1 && b[0] != '0' && b[0] != 0);
    /* Enabling the AP drops the router link + starts a keyed hotspot -> gated.
       Disabling (back to STA) only returns to the already-saved router and must
       work after the enable-reboot clears the unlock, so it is NOT gated. */
    if (on && !s_cfg_authed) { printf("[NZLCFG] direct-AP on: not authed\r\n"); return len; }
    printf("[NZLCFG] direct-AP %s\r\n", on ? "ON" : "OFF");
    JK_BleDirectAP(on);
    return len;
}

static struct bt_gatt_attr cfg_attrs[] = {
    BT_GATT_PRIMARY_SERVICE(NZLCFG_SVC),
    BT_GATT_CHARACTERISTIC(NZLCFG_AUTH, BT_GATT_CHRC_WRITE | BT_GATT_CHRC_WRITE_WITHOUT_RESP,
                           BT_GATT_PERM_WRITE, NULL, cfg_auth_write, NULL),
    BT_GATT_CHARACTERISTIC(NZLCFG_STAT, BT_GATT_CHRC_READ | BT_GATT_CHRC_NOTIFY,
                           BT_GATT_PERM_READ, cfg_stat_read, NULL, NULL),
    BT_GATT_CCC(cfg_stat_ccc, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
    BT_GATT_CHARACTERISTIC(NZLCFG_SETW, BT_GATT_CHRC_WRITE | BT_GATT_CHRC_WRITE_WITHOUT_RESP,
                           BT_GATT_PERM_WRITE, NULL, cfg_setw_write, NULL),
    BT_GATT_CHARACTERISTIC(NZLCFG_FORG, BT_GATT_CHRC_WRITE | BT_GATT_CHRC_WRITE_WITHOUT_RESP,
                           BT_GATT_PERM_WRITE, NULL, cfg_forg_write, NULL),
    BT_GATT_CHARACTERISTIC(NZLCFG_NAME, BT_GATT_CHRC_WRITE | BT_GATT_CHRC_WRITE_WITHOUT_RESP,
                           BT_GATT_PERM_WRITE, NULL, cfg_name_write, NULL),
    BT_GATT_CHARACTERISTIC(NZLCFG_SCAN, BT_GATT_CHRC_READ | BT_GATT_CHRC_WRITE | BT_GATT_CHRC_WRITE_WITHOUT_RESP | BT_GATT_CHRC_NOTIFY,
                           BT_GATT_PERM_READ | BT_GATT_PERM_WRITE, cfg_scan_read, cfg_scan_write, NULL),
    BT_GATT_CCC(cfg_scan_ccc, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
    BT_GATT_CHARACTERISTIC(NZLCFG_DAP, BT_GATT_CHRC_WRITE | BT_GATT_CHRC_WRITE_WITHOUT_RESP,
                           BT_GATT_PERM_WRITE, NULL, cfg_dap_write, NULL),
};
static struct bt_gatt_service cfg_svc = BT_GATT_SERVICE(cfg_attrs);
/* Status char declaration attr for notify: PRIMARY[0] AUTH[1,2] STAT[3,4] CCC[5]..
   Notify on the declaration index [3] (Zephyr resolves decl->value; matches the
   validated JK-clone notify on nzl_attrs[1]). */
#define CFG_STAT_ATTR (&cfg_attrs[3])
/* SCAN char declaration index: ...NAME[10,11] SCAN[12,13] CCC[14]. Notify on the
   declaration index [12] (same decl->value pattern as CFG_STAT_ATTR). */
#define CFG_SCAN_ATTR (&cfg_attrs[12])

/* ~4 Hz: stream the live JK cell-info frame (FFE1) and push a Status notify when
   it changes (e.g. sta_ip appears after join). The frame rate is what the app
   sees as the live-data refresh; paired with the ~5Hz Modbus poll it gives
   near-real-time current (was ~1Hz here + ~1Hz reply-on-request = ~2-3s lag). */
static void cfg_status_task(void *arg)
{
    (void)arg;
    for (;;) {
        vTaskDelay(250 / portTICK_PERIOD_MS);   /* ~4Hz: stream live frame + status */
        if (s_conn && s_stat_notify) {
            int n = JK_BleBuildStatus(s_stat_buf, sizeof(s_stat_buf), s_cfg_authed);
            if (n > 0 && strcmp(s_stat_buf, s_stat_last) != 0) {
                strncpy(s_stat_last, s_stat_buf, sizeof(s_stat_last) - 1);
                s_stat_last[sizeof(s_stat_last) - 1] = 0;
                bt_gatt_notify(s_conn, CFG_STAT_ATTR, s_stat_buf, n);
            }
        }
        /* 1Hz live cell-info stream (FFE1), like a real JK BMS. Sole frame sender.
           Skips silently when there is no live pack data (frame builder returns 0),
           so we never fabricate telemetry. */
        if (s_conn && s_notify_en && s_stream) {
            if (JK_BuildBleCellInfoFrame(s_stream_frame)) {
                nzl_send_frame(s_stream_frame, JK_FRAME_LEN);
            }
        }
    }
}

/* A106 scan worker: when the app writes A106 (s_scan_req), run the blocking
   Wi-Fi scan here (off the BLE callback) and stream each network back as a
   notify: {"ssid":"..","rssi":-45} per AP, then {"end":1}. No scan is run
   unless the app has subscribed to A106 notifications. */
static nzl_ap_t s_scan_list[24];
static void cfg_scan_task(void *arg)
{
    (void)arg;
    for (;;) {
        vTaskDelay(150 / portTICK_PERIOD_MS);
        if (!(s_conn && s_scan_req)) continue;   /* run on write even if app only READs */
        s_scan_req = false;
        int n = NZL_WifiScan(s_scan_list, (int)ARRAY_SIZE(s_scan_list));
        int i, used = 1;
        s_scan_json[0] = '[';
        for (i = 0; i < n; i++) {
            int rem = (int)sizeof(s_scan_json) - used - 2;   /* reserve "]" + NUL */
            int w;
            if (rem < 60) break;
            w = snprintf(s_scan_json + used, rem, "%s{\"ssid\":\"%s\",\"rssi\":%d}",
                         i ? "," : "", s_scan_list[i].ssid, s_scan_list[i].rssi);
            if (w < 0 || w >= rem) break;                    /* would truncate -> stop clean */
            used += w;
            if (s_conn && s_scan_notify) {                   /* also stream for notify clients */
                char line[80];
                int ln = snprintf(line, sizeof(line), "{\"ssid\":\"%s\",\"rssi\":%d}",
                                  s_scan_list[i].ssid, s_scan_list[i].rssi);
                bt_gatt_notify(s_conn, CFG_SCAN_ATTR, line, ln);
                vTaskDelay(25 / portTICK_PERIOD_MS);
            }
        }
        s_scan_json[used++] = ']';
        s_scan_json[used] = 0;
        if (s_conn && s_scan_notify) {
            static const char endm[] = "{\"end\":1}";
            bt_gatt_notify(s_conn, CFG_SCAN_ATTR, endm, sizeof(endm) - 1);
        }
    }
}

static void nzl_bt_ready(int err)
{
    if (err) { printf("[NZLBLE] bt_enable err %d\r\n", err); return; }
    printf("[NZLBLE] host ready\r\n");
    JK_EnsureProvisioned();     /* first boot after a flash: make + print a login code */
    bt_set_name(s_name);
    bt_conn_cb_register(&nzl_conn_cb);
    err = bt_gatt_service_register(&nzl_svc);
    printf("[NZLBLE] gatt service register %s\r\n", err ? "FAIL" : "ok");
    err = bt_gatt_service_register(&cfg_svc);
    printf("[NZLCFG] config service register %s\r\n", err ? "FAIL" : "ok");
    xTaskCreate(cfg_status_task, "nzlcfg", 1024, NULL, 10, NULL);
    xTaskCreate(cfg_scan_task, "nzlscan", 2048, NULL, 9, NULL);   /* A106 Wi-Fi scan */
    s_ble_ready = true;
    nzl_adv_start();
#if defined(NZL_BLE_BRIDGE)
    /* Bridge mode: bring up the BLE-central link to the pack. It manages app-facing
       advertising via OBK_BLE_PeripheralAdv() (adv while searching, off while linked). */
    OBK_BLE_Central_Start();
#endif
}

/* Called once from the app after Main_Init() (WiFi fw already up for coexistence). */
void OBK_BLE_Start(void)
{
    printf("[NZLBLE] starting JK BMS GATT clone (FFE0/FFE1)...\r\n");
    ble_controller_init(configMAX_PRIORITIES - 1);
    hci_driver_init();
    bt_enable(nzl_bt_ready);
}
