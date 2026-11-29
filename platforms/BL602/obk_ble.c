/*
 * NZ Lithium - BL602 BLE peripheral for the JK BMS WiFi/BLE gateway dongle.
 *
 * Phase 2: get the dongle ADVERTISING as a connectable peripheral and expose a
 * GATT service with:
 *   - a NOTIFY characteristic  (dongle -> app)  : BMS data out (fed from the TTL
 *                                                 UART link in a later phase via
 *                                                 OBK_BLE_Notify()).
 *   - a WRITE  characteristic  (app -> dongle)  : app commands in.
 *
 * This is a PURE PERIPHERAL / BROADCASTER. It never scans, never connects out,
 * never acts as a BLE central. Data source is the wired TTL feed, pushed out
 * over BLE (and, separately, WiFi). See platforms/BL602/pre_build.sh for how this
 * file + the build flags get spliced into the bl602_sharedApp SDK target, and
 * the memory note project_nzl_gateway_product for the product architecture.
 *
 * Phase 3 TODO: swap the placeholder 128-bit UUIDs below for the JK BMS service +
 * characteristic UUIDs (see the jkbms-protocol skill) and format the NOTIFY
 * payloads as JK frames, so the NZ Lithium app connects to the dongle thinking it
 * is the BMS. Also wire s_name to OpenBeken's per-pack ShortName.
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

/* ---- Placeholder NZL service UUIDs (little-endian byte order for DECLARE_128).
 * Swapped for the JK BMS UUIDs in Phase 3. ------------------------------------ */
#define NZL_UUID_SVC BT_UUID_DECLARE_128( \
    0x00,0xff,0x01,0x00, 0x6e,0x6c, 0x7a,0x6e, 0x6c,0x69, 0x74,0x68,0x69,0x75,0x6d,0x00)
#define NZL_UUID_TX  BT_UUID_DECLARE_128( /* NOTIFY: dongle -> app */ \
    0x00,0xff,0x02,0x00, 0x6e,0x6c, 0x7a,0x6e, 0x6c,0x69, 0x74,0x68,0x69,0x75,0x6d,0x00)
#define NZL_UUID_RX  BT_UUID_DECLARE_128( /* WRITE:  app -> dongle */ \
    0x00,0xff,0x03,0x00, 0x6e,0x6c, 0x7a,0x6e, 0x6c,0x69, 0x74,0x68,0x69,0x75,0x6d,0x00)

static struct bt_conn *s_conn = NULL;
static volatile bool s_notify_en = false;
/* Phase 2: static name. Phase 3: set per-pack from OpenBeken ShortName. */
static char s_name[24] = "NZL_BMS";

static void nzl_ccc_changed(const struct bt_gatt_attr *attr, u16_t value)
{
    s_notify_en = (value == BT_GATT_CCC_NOTIFY);
    printf("[NZLBLE] notify %s\r\n", s_notify_en ? "ON" : "OFF");
}

static int nzl_on_write(struct bt_conn *conn, const struct bt_gatt_attr *attr,
                        const void *buf, u16_t len, u16_t offset, u8_t flags)
{
    printf("[NZLBLE] rx %u bytes\r\n", (unsigned)len);
    /* Phase 3: forward to the TTL / command handler. */
    return len;
}

static struct bt_gatt_attr nzl_attrs[] = {
    BT_GATT_PRIMARY_SERVICE(NZL_UUID_SVC),
    BT_GATT_CHARACTERISTIC(NZL_UUID_TX,
                           BT_GATT_CHRC_NOTIFY,
                           BT_GATT_PERM_READ,
                           NULL, NULL, NULL),
    BT_GATT_CCC(nzl_ccc_changed, BT_GATT_PERM_READ | BT_GATT_PERM_WRITE),
    BT_GATT_CHARACTERISTIC(NZL_UUID_RX,
                           BT_GATT_CHRC_WRITE | BT_GATT_CHRC_WRITE_WITHOUT_RESP,
                           BT_GATT_PERM_READ | BT_GATT_PERM_WRITE,
                           NULL, nzl_on_write, NULL),
};
static struct bt_gatt_service nzl_svc = BT_GATT_SERVICE(nzl_attrs);

/* Advertising payload: flags only; BT_LE_ADV_CONN_NAME appends the device name. */
static const struct bt_data nzl_ad[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
};

static void nzl_adv_start(void)
{
    int err = bt_le_adv_start(BT_LE_ADV_CONN_NAME, nzl_ad, ARRAY_SIZE(nzl_ad), NULL, 0);
    printf("[NZLBLE] advertising as '%s' (start err %d)\r\n", s_name, err);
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
    nzl_adv_start(); /* go back to advertising */
}

static struct bt_conn_cb nzl_conn_cb = {
    .connected = nzl_connected,
    .disconnected = nzl_disconnected,
};

/* Push a BMS frame to the connected app (called from the TTL RX path in Phase 3). */
void OBK_BLE_Notify(const uint8_t *data, uint16_t len)
{
    if (s_conn && s_notify_en) {
        bt_gatt_notify(s_conn, &nzl_attrs[1], data, len);
    }
}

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
    printf("[NZLBLE] starting BLE peripheral (WiFi+BLE coexist)...\r\n");
    ble_controller_init(configMAX_PRIORITIES - 1);
    hci_driver_init();
    bt_enable(nzl_bt_ready);
}
