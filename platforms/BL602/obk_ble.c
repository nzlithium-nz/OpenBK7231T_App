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

#ifndef ARRAY_SIZE
#define ARRAY_SIZE(a) (sizeof(a) / sizeof((a)[0]))
#endif

/* Build the 300-byte JK02 cell-info frame from the live Modbus snapshot. */
extern int JK_BuildBleCellInfoFrame(unsigned char *f /* [300] */);

/* JK BMS GATT: 16-bit service FFE0, characteristic FFE1 (notify + write). */
#define JK_SVC  BT_UUID_DECLARE_16(0xFFE0)
#define JK_CHR  BT_UUID_DECLARE_16(0xFFE1)

#define JK_FRAME_LEN 300

static struct bt_conn *s_conn = NULL;
static volatile bool s_notify_en = false;
/* Name MUST contain "nzlfp" (case-insensitive): the NZ Lithium app's scan
   screen filters BLE results on platformName.contains('nzlfp') - see
   nzlithium_app lib/screens/scan_screen.dart. Else the dongle is hidden. */
static char s_name[24] = "NzLfp-BMS";
static uint8_t s_frame[JK_FRAME_LEN];

static void nzl_ccc_changed(const struct bt_gatt_attr *attr, u16_t value)
{
    s_notify_en = (value == BT_GATT_CCC_NOTIFY);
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
        if (cmd == 0x96) {                 /* cell info -> 300-byte JK02 frame */
            JK_BuildBleCellInfoFrame(s_frame);
            nzl_send_frame(s_frame, JK_FRAME_LEN);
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

static void nzl_adv_start(void)
{
    int err = bt_le_adv_start(BT_LE_ADV_CONN_NAME, nzl_ad, ARRAY_SIZE(nzl_ad), NULL, 0);
    printf("[NZLBLE] advertising as '%s' svc FFE0 (start err %d)\r\n", s_name, err);
}

static void nzl_connected(struct bt_conn *conn, u8_t err)
{
    if (err) { printf("[NZLBLE] connect failed (0x%02x)\r\n", err); return; }
    s_conn = conn;
    printf("[NZLBLE] CONNECTED\r\n");
}

static void nzl_disconnected(struct bt_conn *conn, u8_t reason)
{
    printf("[NZLBLE] DISCONNECTED (0x%02x)\r\n", reason);
    s_conn = NULL;
    s_notify_en = false;
    nzl_adv_start();
}

static struct bt_conn_cb nzl_conn_cb = {
    .connected = nzl_connected,
    .disconnected = nzl_disconnected,
};

static void nzl_bt_ready(int err)
{
    if (err) { printf("[NZLBLE] bt_enable err %d\r\n", err); return; }
    printf("[NZLBLE] host ready\r\n");
    bt_set_name(s_name);
    bt_conn_cb_register(&nzl_conn_cb);
    err = bt_gatt_service_register(&nzl_svc);
    printf("[NZLBLE] gatt service register %s\r\n", err ? "FAIL" : "ok");
    nzl_adv_start();
}

/* Called once from the app after Main_Init() (WiFi fw already up for coexistence). */
void OBK_BLE_Start(void)
{
    printf("[NZLBLE] starting JK BMS GATT clone (FFE0/FFE1)...\r\n");
    ble_controller_init(configMAX_PRIORITIES - 1);
    hci_driver_init();
    bt_enable(nzl_bt_ready);
}
