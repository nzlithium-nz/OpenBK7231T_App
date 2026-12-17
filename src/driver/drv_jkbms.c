// JK BMS gateway driver for OpenBeken (Beken BK7238, salvaged DALY dongle).
// -------------------------------------------------------------------------
// Reads a JK BMS over its wired P4 "GPS" port, which speaks MODBUS RTU
// (NOT the BLE AA55 protocol): slave 1, 115200 8N1, function 0x03,
// live block @ 0x1200 (110 regs = 220 bytes), values BIG-ENDIAN.
// Register map bench-verified in the nzl_display project.
//
// UART: uses BK_UART_2 (UART_PORT_INDEX_1 = P0 tx / P1 rx) so the log UART
// (UART1 / P10-P11) is left alone. Start with:  startDriver JKBMS
//
// Diagnostics, because a Modbus slave answers a bad frame with total silence
// (indistinguishable from a dead wire): the web page always reports how many
// bytes arrived plus a hex dump, and the link parameters are settable at
// runtime so probing needs no reflash:
//     JKaddr <n>     slave address (try 0 - a JK answers on 0 too)
//     JKbaud <n>     baud rate
//     JKsend <hex>   send a raw frame, CRC appended automatically
#include "../obk_config.h"

#if ENABLE_DRIVER_JKBMS

#include "../new_common.h"
#include "../new_cfg.h"
#include "../new_pins.h"
#include "../cmnds/cmd_public.h"
#include "../httpserver/new_http.h"
#include "../logging/logging.h"
#include "../hal/hal_wifi.h"
#include "../hal/hal_pins.h"
#include "drv_uart.h"
#include "drv_jkbms.h"

#define JK_UART_PORT      UART_PORT_INDEX_1   // BK_UART_2, P0/P1
#define JK_BAUD           115200
#define JK_SLAVE          1
#define JK_FN_READ        0x03
#define JK_REG_LIVE       0x1200
#define JK_LIVE_REGS      110      // 220 bytes
#define JK_RXBUF          320

// live-block byte offsets
#define LV_CELL_BASE  0x00
#define LV_CELL_MASK  0x40
#define LV_CELL_AVG   0x44
#define LV_CELL_DELTA 0x46
#define LV_TEMP_MOS   0x8A
#define LV_PACK_MV    0x90
#define LV_PACK_MW    0x94
#define LV_PACK_MA    0x98
#define LV_TEMP_BAT1  0x9C
#define LV_TEMP_BAT2  0x9E
#define LV_ALARMS     0xA0
#define LV_SOC        0xA7
#define LV_CAP_REMAIN 0xA8
#define LV_CAP_FULL   0xAC
#define LV_CYCLES     0xB0
#define LV_SOH        0xB8
#define LV_CHARGE_MOS 0xC0
#define LV_DSG_MOS    0xC1
#define MAX_CELLS     32

// link parameters, runtime-settable
static int      g_slave = JK_SLAVE;
static int      g_baud  = JK_BAUD;

// decoded snapshot for the HTTP page
static bool     g_valid = false;
static uint32_t g_polls = 0, g_ok = 0, g_bad = 0;
static float    g_packV, g_packA, g_powerW;
static int      g_soc, g_soh, g_cells;
static float    g_avgV, g_deltaV, g_tMos, g_tB1, g_tB2, g_remainAh, g_designAh;
static uint32_t g_cycles, g_alarms;
static int      g_chgMos, g_dsgMos;
static uint16_t g_cellMv[MAX_CELLS];
static int      g_cellMinIdx = -1, g_cellMaxIdx = -1;
static char     g_lastErr[40] = "startup";

// Rolling window of recent poll results. Cumulative totals alone are
// misleading: a link that was broken for an hour and has since been fixed
// still shows a huge 'bad' count, which reads as an ongoing fault when it is
// actually ancient history. This says what the link is doing RIGHT NOW.
#define JK_HIST 60
static uint8_t  g_hist[JK_HIST];
static int      g_histPos = 0, g_histLen = 0;

// rx diagnostics
static int      g_rxSeen = 0;      // bytes waiting at the top of this poll
static int      g_rxMax = 0;       // most bytes ever seen in one poll
static char     g_rawHex[100] = "";

// big-endian readers
static uint16_t rdU16(const byte* p){ return (uint16_t)((p[0]<<8)|p[1]); }
static int16_t  rdI16(const byte* p){ return (int16_t)rdU16(p); }
static uint32_t rdU32(const byte* p){ return ((uint32_t)p[0]<<24)|((uint32_t)p[1]<<16)|((uint32_t)p[2]<<8)|p[3]; }
static int32_t  rdI32(const byte* p){ return (int32_t)rdU32(p); }

static uint16_t jk_crc16(const byte* b, int n){
    uint16_t c = 0xFFFF;
    for (int i = 0; i < n; i++){ c ^= b[i];
        for (int k = 0; k < 8; k++) c = (c & 1) ? ((c >> 1) ^ 0xA001) : (c >> 1); }
    return c;
}

static void jk_decode(const byte* p){
    uint32_t mask = rdU32(p + LV_CELL_MASK);
    int good = 0; uint16_t lo = 0xFFFF, hi = 0;
    g_cellMinIdx = g_cellMaxIdx = -1;
    for (int c = 0; c < MAX_CELLS; c++){
        uint16_t mv = rdU16(p + LV_CELL_BASE + c*2);
        if (!(mask & (1UL << c)) || mv < 1000 || mv > 4600){ g_cellMv[c] = 0; continue; }
        g_cellMv[c] = mv; good++;
        if (mv < lo){ lo = mv; g_cellMinIdx = c; }
        if (mv > hi){ hi = mv; g_cellMaxIdx = c; }
    }
    g_cells    = good;
    g_avgV     = rdU16(p + LV_CELL_AVG) / 1000.0f;
    g_deltaV   = rdU16(p + LV_CELL_DELTA) / 1000.0f;
    g_packV    = rdU32(p + LV_PACK_MV) / 1000.0f;
    g_packA    = rdI32(p + LV_PACK_MA) / 1000.0f;
    g_powerW   = rdU32(p + LV_PACK_MW) / 1000.0f;
    g_tMos     = rdI16(p + LV_TEMP_MOS) / 10.0f;
    g_tB1      = rdI16(p + LV_TEMP_BAT1) / 10.0f;
    g_tB2      = rdI16(p + LV_TEMP_BAT2) / 10.0f;
    g_alarms   = rdU32(p + LV_ALARMS);
    g_soc      = p[LV_SOC];  if (g_soc > 100) g_soc = 100;
    g_soh      = p[LV_SOH];  if (g_soh > 100) g_soh = 100;
    g_remainAh = rdI32(p + LV_CAP_REMAIN) / 1000.0f;
    g_designAh = rdU32(p + LV_CAP_FULL) / 1000.0f;
    g_cycles   = rdU32(p + LV_CYCLES);
    g_chgMos   = p[LV_CHARGE_MOS] != 0;
    g_dsgMos   = p[LV_DSG_MOS] != 0;
    g_valid    = true;

    // publish key values as channels (for MQTT / automation)
    CHANNEL_Set(1, g_soc, 0);                            // SOC %
    CHANNEL_Set(2, (int)(g_packV * 100.0f + 0.5f), 0);   // pack centivolts
    CHANNEL_Set(3, (int)(g_packA * 100.0f), 0);          // current centiamps (signed)
    CHANNEL_Set(4, (int)g_powerW, 0);                    // power W
    CHANNEL_Set(5, (int)(g_deltaV * 1000.0f + 0.5f), 0); // cell delta mV
}

#if defined(NZL_BLE_BRIDGE)
// ===================================================================
// BLE-CENTRAL BRIDGE (Mode A): data source is the BMS's own BLE, not the wired
// Modbus port. platforms/BL602/obk_ble_central.c holds a BLE-central link to the
// pack, reassembles JK02 frames, and calls JK_OnBleFrame() here. We store the raw
// 0x96/0x97 frames (served verbatim over WiFi at /nzl/frame + /nzl/devinfo, so the
// app's own JK decoder is authoritative) and do a minimal scalar decode into the
// SAME globals the Modbus path fills, so /nzl/status + /nzl/data keep working.
// See platforms/BL602/BLE_CENTRAL_BRIDGE.md.
// ===================================================================
static unsigned char g_bleCell[300]; static int g_bleCellLen = 0;   // raw 0x96
static unsigned char g_bleDev[300];  static int g_bleDevLen  = 0;   // raw 0x97
// seqlock: the raw frames are written by the decode task and read by HTTP client
// threads (/nzl/frame, /nzl/devinfo). odd = write in progress. Readers snapshot
// under it so a frame can never be served half-overwritten. JK_CBAR() is a compiler
// barrier so the buffer copy can't be reordered across the sequence bump.
static volatile unsigned g_bleSeq = 0;
#define JK_CBAR() __asm__ __volatile__("" ::: "memory")
static int  g_jkDataOffset = 0;      // 0 for <=24S, 16 for 32S (from devinfo; bench-pin)
static unsigned char g_bridgeMac[6]; static int g_bridgeLocked = 0;

// little-endian readers (JK BLE frames are LE; the Modbus block above is BE)
static uint16_t rdU16le(const byte* p){ return (uint16_t)(p[0] | (p[1]<<8)); }
static uint32_t rdU32le(const byte* p){ return (uint32_t)p[0] | ((uint32_t)p[1]<<8) | ((uint32_t)p[2]<<16) | ((uint32_t)p[3]<<24); }

// Minimal scalar decode of a real JK02 cell-info (0x96) frame into the globals.
// Offsets mirror JK_BuildBleCellInfoFrame (the dongle's 24S clone == real 24S
// layout, dataOffset 0); g_jkDataOffset shifts the post-cell block for 32S.
// NON-authoritative (liveness/monitor only): the app decodes /nzl/frame itself.
static void JK_DecodeBleCell(const unsigned char* f, int n){
    int c, good = 0; uint16_t lo = 0xFFFF, hi = 0; uint32_t cellsum = 0;
    g_cellMinIdx = g_cellMaxIdx = -1;
    for (c = 0; c < MAX_CELLS; c++){
        uint16_t mv;
        if (6 + c*2 + 2 > n){ g_cellMv[c] = 0; continue; }
        mv = rdU16le(f + 6 + c*2);
        if (mv < 1000 || mv > 4600){ g_cellMv[c] = 0; continue; }
        g_cellMv[c] = mv; good++; cellsum += mv;
        if (mv < lo){ lo = mv; g_cellMinIdx = c; }
        if (mv > hi){ hi = mv; g_cellMaxIdx = c; }
    }
    g_cells  = good;
    g_deltaV = good ? (hi - lo) / 1000.0f : 0.0f;
    g_avgV   = good ? ((lo + hi) / 2) / 1000.0f : 0.0f;
    g_valid  = (good > 0);
    if (good > 0) strcpy(g_lastErr, "ok");   // bridge path: data is flowing -> online

    /* Self-calibrating scalar-block offset. The post-cell block (pack V/A, temps,
       SOC, capacity, cycles) sits at a frame offset that differs between JK02
       variants (24S vs 32S vs others), so a hardcoded guess decoded garbage on
       real packs (the old g_jkDataOffset default of 0 read packV from zero-pad).
       Instead we anchor on an invariant: total pack voltage (u32 LE, mV) equals
       the sum of the series cells (equal at rest). Find the u32 matching that sum
       and derive the shift 'o' relative to the 24S base layout (packV@118). This
       self-pins per pack with no model table. Verified on a real JK_B2A8S30P /
       392 Ah pack: packV found @150 => o=32, which then correctly lands temps
       @162/164 (20.1C), remainAh @174 (388.2), designAh @178 (392.0 == nameplate). */
    if (good > 0 && cellsum >= 2000){
        int probe, best = -1; uint32_t bestd = 500;   /* within 0.5 V of the cell sum */
        for (probe = 70; probe + 4 <= n; probe++){
            uint32_t v = rdU32le(f + probe);
            uint32_t d = (v > cellsum) ? (v - cellsum) : (cellsum - v);
            if (d < bestd){ bestd = d; best = probe; }
        }
        if (best >= 0){
            int o = best - 118;             /* shift vs the 24S base offsets */
            g_jkDataOffset = o;             /* surfaced for diagnostics */
            if (118 + o >= 0 && 150 + o + 4 <= n){
                g_packV    = rdU32le(f + 118 + o) / 1000.0f;
                g_packA    = (int32_t)rdU32le(f + 126 + o) / 1000.0f;
                g_powerW   = g_packV * g_packA;
                g_tB1      = (int16_t)rdU16le(f + 130 + o) / 10.0f;
                g_tB2      = (int16_t)rdU16le(f + 132 + o) / 10.0f;
                g_tMos     = (int16_t)rdU16le(f + 134 + o) / 10.0f;
                g_soc      = f[141 + o]; if (g_soc > 100) g_soc = 100;
                g_soh      = 100;            // not in cell-info frame
                g_remainAh = rdU32le(f + 142 + o) / 1000.0f;
                g_designAh = rdU32le(f + 146 + o) / 1000.0f;
                g_cycles   = rdU32le(f + 150 + o);
                g_chgMos   = (166 + o < n) ? (f[166 + o] != 0) : 0;
                g_dsgMos   = (167 + o < n) ? (f[167 + o] != 0) : 0;
            }
        }
    }
    CHANNEL_Set(1, g_soc, 0);
    CHANNEL_Set(2, (int)(g_packV * 100.0f + 0.5f), 0);
    CHANNEL_Set(3, (int)(g_packA * 100.0f), 0);
    CHANNEL_Set(4, (int)g_powerW, 0);
    CHANNEL_Set(5, (int)(g_deltaV * 1000.0f + 0.5f), 0);
}

// Called by the central module for every reassembled JK frame from the BMS.
void JK_OnBleFrame(const unsigned char* f, int n){
    if (n < 5) return;
    if (f[4] == 0x03){                   // device info (0x97 response)
        int c = n < 300 ? n : 300;
        g_bleSeq++; JK_CBAR();           // begin write (odd)
        memcpy(g_bleDev, f, c); g_bleDevLen = c;
        JK_CBAR(); g_bleSeq++;           // end write (even)
        // TODO(bench): derive 24S vs 32S from the model string / cell count and
        // set g_jkDataOffset (0 or 16). Default 0 until pinned on a real pack.
        return;
    }
    if (f[4] == 0x02){                   // cell info (0x96 response)
        int c = n < 300 ? n : 300;
        g_bleSeq++; JK_CBAR();           // begin write (odd)
        memcpy(g_bleCell, f, c); g_bleCellLen = c;
        JK_CBAR(); g_bleSeq++;           // end write (even)
        JK_DecodeBleCell(f, c);
    }
}

// Central module API (platforms/BL602/obk_ble_central.c).
extern void OBK_BLE_Central_RequestScan(void);
extern int  OBK_BLE_Central_GetScanJson(char *out, int cap);
extern void OBK_BLE_Central_Adopt(const unsigned char val6[6]);
extern void OBK_BLE_Central_Forget(void);
extern void OBK_BLE_Central_Stats(unsigned *connects, unsigned *drops, unsigned *frames, unsigned *up_s,
                                  unsigned *rxnotify, unsigned *rxbytes, unsigned *last_reason, unsigned *last_uplen);
extern int  OBK_BLE_Central_Dbg(char *out, int cap);

// The adopted BMS MAC persists in the (unused-on-this-product) MQTT-USERNAME config
// slot as a conventional MSB-first string "AA:BB:CC:DD:EE:FF". easyflash-backed,
// so it survives power cycles; wiped by the ES0 factory reset (not the dev code).
// CRITICAL: it must NOT live in the MQTT-HOST slot. A non-empty MQTT host makes the
// OpenBeken MQTT client try to connect to that "hostname" (here a MAC string) every
// second - endless DNS/TCP churn that crashes the BL602 WiFi stack under load, which
// is exactly what happened when a pack was adopted. username/pass are inert unless a
// (never-set) host triggers a connect, so they are safe to use as plain storage.
#define JK_BRIDGE_MAC_SLOT_GET  CFG_GetMQTTUserName
#define JK_BRIDGE_MAC_SLOT_SET  CFG_SetMQTTUserName

// Parse "AA:BB:CC:DD:EE:FF" (MSB-first) -> address byte order val[0]=LSB. 1 = ok.
static int JK_MacStrToVal(const char *s, unsigned char val[6]){
    unsigned int b[6]; int i;
    if (!s || !s[0]) return 0;
    if (sscanf(s, "%x:%x:%x:%x:%x:%x", &b[0],&b[1],&b[2],&b[3],&b[4],&b[5]) != 6) return 0;
    for (i=0;i<6;i++){ if (b[i] > 0xFF) return 0; val[i] = (unsigned char)b[5-i]; }  // reverse
    return 1;
}

// The central asks which pack to connect to: the persisted adopted MAC (val order).
int JK_GetBridgeTarget(unsigned char a[6]){
    return JK_MacStrToVal(JK_BRIDGE_MAC_SLOT_GET(), a);
}

// The central reports lock/unlock of the BMS link (drives /nzl/id + liveness).
void JK_SetBridgeLocked(const unsigned char a[6], int locked){
    memcpy(g_bridgeMac, a, 6); g_bridgeLocked = locked;
    if (!locked) g_valid = false;        // link down -> never serve stale data
    snprintf(g_lastErr, sizeof(g_lastErr), locked ? "BLE linked" : "BLE searching");
}

// GET /nzl/bmsscan - trigger/poll a BLE discovery scan for nearby JK packs.
// Returns {"scanning":N,"bms":[{"mac","name","rssi"},...]}; the app polls this
// until scanning:0. The first call kicks the scan off; later calls return results.
static int JK_HttpBmsScan(http_request_t* request){
    static char j[1200];
    int n;
    http_setup(request, httpMimeTypeJson);
    OBK_BLE_Central_RequestScan();
    n = OBK_BLE_Central_GetScanJson(j, sizeof(j));
    if (n > 0) poststr(request, j);
    else       poststr(request, "{\"scanning\":1,\"bms\":[]}");
    return 0;
}

// GET /nzl/bmsadopt?mac=AA:BB:CC:DD:EE:FF - link this dongle to that pack
// (persists the MAC + starts the BLE-central connection).
static int JK_HttpBmsAdopt(http_request_t* request){
    char mac[24]; unsigned char val[6];
    http_setup(request, httpMimeTypeJson);
    if (!http_getArg(request->url, "mac", mac, sizeof(mac)) || !JK_MacStrToVal(mac, val)){
        poststr(request, "{\"ok\":false,\"err\":\"bad mac\"}");
        return 0;
    }
    JK_BRIDGE_MAC_SLOT_SET(mac);        // persist (MSB-first string, easyflash)
    OBK_BLE_Central_Adopt(val);         // (re)connect to it
    poststr(request, "{\"ok\":true}");
    return 0;
}

// GET /nzl/bmsforget - drop the adopted pack; dongle returns to setup/idle.
static int JK_HttpBmsForget(http_request_t* request){
    http_setup(request, httpMimeTypeJson);
    JK_BRIDGE_MAC_SLOT_SET("");
    OBK_BLE_Central_Forget();
    // drop the last pack's cached frames so /nzl/frame + /nzl/data can't serve stale
    // data from a pack we just forgot (seqlock-guarded against a concurrent reader).
    g_bleSeq++;
    g_bleCellLen = 0; g_bleDevLen = 0; g_valid = false;
    g_bleSeq++;
    poststr(request, "{\"ok\":true}");
    return 0;
}

// GET /nzl/bmsdbg - GATT-setup diagnostics for a no-data link (handles, subscribe
// and write return codes, rx counters). Dev/bench only.
static int JK_HttpBmsDbg(http_request_t* request){
    char j[512];
    http_setup(request, httpMimeTypeJson);
    OBK_BLE_Central_Dbg(j, sizeof(j));
    poststr(request, j);
    return 0;
}
#endif // NZL_BLE_BRIDGE

static bool jk_try_parse(void){
    int cs = g_rxSeen;
    if (cs == 0){ strcpy(g_lastErr, "SILENT - 0 bytes back"); return false; }
    if (cs < 5){ snprintf(g_lastErr, sizeof(g_lastErr), "runt - only %i bytes", cs); return false; }
    // resync to our slave address
    while (cs > 0 && UART_GetByteEx(JK_UART_PORT, 0) != g_slave){
        UART_ConsumeBytesEx(JK_UART_PORT, 1); cs--;
    }
    if (cs < 3){ strcpy(g_lastErr, "noise - no addr byte"); return false; }
    byte fn = UART_GetByteEx(JK_UART_PORT, 1);
    if (fn & 0x80){
        byte ex = UART_GetByteEx(JK_UART_PORT, 2);
        UART_ConsumeBytesEx(JK_UART_PORT, cs);
        // an exception reply is GOOD NEWS: the wiring works and it speaks Modbus
        snprintf(g_lastErr, sizeof(g_lastErr), "modbus exception 0x%02X (link OK)", ex);
        return false;
    }
    if (fn != JK_FN_READ){ UART_ConsumeBytesEx(JK_UART_PORT, 1); strcpy(g_lastErr, "bad function code"); return false; }
    byte nb = UART_GetByteEx(JK_UART_PORT, 2);
    int total = 3 + nb + 2;
    if (cs < total){ snprintf(g_lastErr, sizeof(g_lastErr), "partial %i of %i bytes", cs, total); return false; }
    static byte buf[JK_RXBUF];
    if (total > (int)sizeof(buf)){ UART_ConsumeBytesEx(JK_UART_PORT, cs); strcpy(g_lastErr, "oversize frame"); return false; }
    for (int i = 0; i < total; i++) buf[i] = UART_GetByteEx(JK_UART_PORT, i);
    UART_ConsumeBytesEx(JK_UART_PORT, total);
    uint16_t got = buf[3+nb] | (buf[4+nb] << 8);
    if (got != jk_crc16(buf, 3+nb)){ strcpy(g_lastErr, "CRC mismatch"); return false; }
    if (nb < 0xC2){ snprintf(g_lastErr, sizeof(g_lastErr), "short block (%i B)", nb); return false; }
    jk_decode(buf + 3);
    strcpy(g_lastErr, "ok");
    return true;
}

static void jk_send_request(void){
    byte req[8];
    req[0] = g_slave; req[1] = JK_FN_READ;
    req[2] = JK_REG_LIVE >> 8; req[3] = JK_REG_LIVE & 0xFF;
    req[4] = JK_LIVE_REGS >> 8; req[5] = JK_LIVE_REGS & 0xFF;
    uint16_t c = jk_crc16(req, 6);
    req[6] = c & 0xFF; req[7] = c >> 8;
    for (int i = 0; i < 8; i++) UART_SendByteEx(JK_UART_PORT, req[i]);
}

static commandResult_t CMD_JKaddr(const void* context, const char* cmd, const char* args, int cmdFlags){
    Tokenizer_TokenizeString(args, 0);
    if (Tokenizer_GetArgsCount() >= 1) g_slave = Tokenizer_GetArgInteger(0);
    ADDLOG_INFO(LOG_FEATURE_GENERAL, "JKBMS: slave address now %i", g_slave);
    return CMD_RES_OK;
}

static commandResult_t CMD_JKbaud(const void* context, const char* cmd, const char* args, int cmdFlags){
    Tokenizer_TokenizeString(args, 0);
    if (Tokenizer_GetArgsCount() >= 1) g_baud = Tokenizer_GetArgInteger(0);
    UART_InitUARTEx(JK_UART_PORT, g_baud, 0, false);
    ADDLOG_INFO(LOG_FEATURE_GENERAL, "JKBMS: baud now %i", g_baud);
    return CMD_RES_OK;
}

// JKsend 01 03 12 00 00 6E   -> CRC appended, frame sent, reply lands in the dump
static commandResult_t CMD_JKsend(const void* context, const char* cmd, const char* args, int cmdFlags){
    byte f[32]; int n = 0;
    while (*args && n < 30)
        f[n++] = CMD_ParseOrExpandHexByte(&args);
    if (n == 0) return CMD_RES_NOT_ENOUGH_ARGUMENTS;
    uint16_t c = jk_crc16(f, n);
    f[n++] = c & 0xFF; f[n++] = c >> 8;
    for (int i = 0; i < n; i++) UART_SendByteEx(JK_UART_PORT, f[i]);
    ADDLOG_INFO(LOG_FEATURE_GENERAL, "JKBMS: sent %i raw bytes", n);
    return CMD_RES_OK;
}

// Switch the dongle between the app's two connection modes. Pure config +
// reboot - it leans entirely on OpenBeken's tested behaviour (empty SSID boots
// a stand-alone AP; a set SSID joins that network), so there is no WiFi HAL
// change and nothing to brick. The AP is OPEN for now (no password) - securing
// it with WPA2 is deferred.
//   JKwifi ap                -> stand-alone AP (its own network, best local range)
//   JKwifi lan <ssid> <pass> -> join a network (home WiFi)
static commandResult_t CMD_JKwifi(const void* context, const char* cmd, const char* args, int cmdFlags){
    Tokenizer_TokenizeString(args, TOKENIZER_ALLOW_QUOTES);
    if (Tokenizer_GetArgsCount() < 1) return CMD_RES_NOT_ENOUGH_ARGUMENTS;
    const char* mode = Tokenizer_GetArg(0);
    if (!strcmp(mode, "ap")){
        CFG_SetWiFiSSID("");                 // empty SSID -> AP mode on next boot
        CFG_SetWiFiPass("");
        ADDLOG_INFO(LOG_FEATURE_GENERAL, "JKBMS: switching to stand-alone AP, rebooting");
        RESET_ScheduleModuleReset(2);
        return CMD_RES_OK;
    }
    if (!strcmp(mode, "lan")){
        if (Tokenizer_GetArgsCount() < 3) return CMD_RES_NOT_ENOUGH_ARGUMENTS;
        CFG_SetWiFiSSID(Tokenizer_GetArg(1));
        CFG_SetWiFiPass(Tokenizer_GetArg(2));
        ADDLOG_INFO(LOG_FEATURE_GENERAL, "JKBMS: joining network '%s', rebooting", Tokenizer_GetArg(1));
        RESET_ScheduleModuleReset(2);
        return CMD_RES_OK;
    }
    return CMD_RES_BAD_ARGUMENT;
}

// ---- NZ Lithium app gateway API ----------------------------------------
// The app already ships a GatewayService (lib/services/gateway_service.dart)
// that polls a gateway over HTTP and renders the result in its normal battery
// screens. We serve the exact contract it expects, so the dongle drops into
// the app with no app changes: add it by IP (or let mDNS find nzlithium.local)
// and the battery appears like any BLE one. auth_required=0 - reading is safe.

// the "gateway" object: ip/hostname/firmware/uptime/connected/total
static void JK_AppendGateway(http_request_t* request){
    char mac[32]; HAL_GetMACStr(mac);
    hprintf255(request, "\"gateway\":{\"ip\":\"%s\",\"hostname\":\"%s\",",
               HAL_GetMyIPString(), CFG_GetShortDeviceName());
    hprintf255(request, "\"firmware\":\"jkbms\",\"uptime\":%i,\"connected\":%i,\"total\":1,\"mac\":\"%s\"}",
               g_secondsElapsed, g_valid ? 1 : 0, mac);
}

// GET /api/status - liveness probe the app uses to validate a gateway IP
static int JK_HttpStatus(http_request_t* request){
    http_setup(request, httpMimeTypeJson);
    poststr(request, "{");
    JK_AppendGateway(request);
    poststr(request, "}");
    return 0;
}

// GET /api/data - {gateway:{...}, batteries:[{...}]}, parsed by _parseBmsData
static int JK_HttpData(http_request_t* request){
    char mac[32]; HAL_GetMACStr(mac);
    http_setup(request, httpMimeTypeJson);
    poststr(request, "{");
    JK_AppendGateway(request);
    poststr(request, ",\"batteries\":[");
    // one battery: the JK on our wired Modbus port. Keyed by the dongle MAC.
    hprintf255(request, "{\"mac\":\"%s\",\"name\":\"%s\",\"online\":%s",
               mac, CFG_GetShortDeviceName(), (g_valid && !strcmp(g_lastErr, "ok")) ? "true" : "false");
    if (g_valid){
        hprintf255(request, ",\"voltage\":%.3f,\"current\":%.3f,\"soc\":%i,\"soh\":%i",
                   g_packV, g_packA, g_soc, g_soh);
        hprintf255(request, ",\"remainAh\":%.2f,\"fullAh\":%.2f,\"cycles\":%u",
                   g_remainAh, g_designAh, (unsigned int)g_cycles);
        hprintf255(request, ",\"temperature\":%.1f,\"temp2\":%.1f,\"mosTemp\":%.1f",
                   g_tB1, g_tB2, g_tMos);
        hprintf255(request, ",\"errorBits\":%u,\"chargeEnabled\":%s,\"dischargeEnabled\":%s",
                   (unsigned int)g_alarms, g_chgMos ? "true" : "false", g_dsgMos ? "true" : "false");
        // cellVoltages: the app wants VOLTS (doubles), not millivolts
        poststr(request, ",\"cellVoltages\":[");
        {
            int c, first = 1;
            for (c = 0; c < MAX_CELLS; c++){
                if (!g_cellMv[c]) continue;
                hprintf255(request, "%s%.3f", first ? "" : ",", g_cellMv[c] / 1000.0f);
                first = 0;
            }
        }
        poststr(request, "]");
    }
    poststr(request, "}]}");
    return 0;
}

// ---- NZ Lithium WiFi setup, served by the dongle (replaces OpenBeken's page) --
// A fresh dongle has no network and boots as its own open AP (JKwifi ap). Join
// that AP, open http://192.168.4.1/wifi, and this branded page takes the home
// network's name + password and reboots the dongle onto it. The app can drive
// the same /wifi/save endpoint instead of the page.
static int JK_HttpWifiPage(http_request_t* request){
    http_setup(request, httpMimeTypeHTML);
    poststr(request, "<!DOCTYPE html><html><head><meta charset='utf-8'>");
    poststr(request, "<meta name='viewport' content='width=device-width,initial-scale=1'>");
    poststr(request, "<title>NZ Lithium - WiFi Setup</title><style>");
    poststr(request, "body{background:#000;color:#fff;font-family:system-ui,Arial,sans-serif;margin:0;padding:26px;text-align:center}");
    poststr(request, ".logo{color:#39FF14;font-weight:800;font-size:23px;letter-spacing:2px}");
    poststr(request, ".sub{color:#888;font-size:13px;margin:4px 0 26px}");
    poststr(request, "form{max-width:340px;margin:0 auto;text-align:left}");
    poststr(request, "label{display:block;color:#aaa;font-size:12px;margin:14px 0 5px}");
    poststr(request, "input{width:100%;box-sizing:border-box;background:#1a1a1a;border:1px solid #333;color:#fff;padding:12px;border-radius:8px;font-size:15px}");
    poststr(request, "button{width:100%;margin-top:24px;background:#39FF14;color:#000;border:0;padding:14px;border-radius:8px;font-size:16px;font-weight:700}");
    poststr(request, ".hint{color:#666;font-size:11px;margin-top:18px}</style></head><body>");
    poststr(request, "<div class='logo'>NZ LITHIUM</div><div class='sub'>Battery Monitor &middot; WiFi Setup</div>");
    poststr(request, "<form action='/wifi/save'>");
    poststr(request, "<label>WiFi network name (SSID)</label>");
    hprintf255(request, "<input name='ssid' value='%s' autocapitalize='off' autocorrect='off' autocomplete='off'>", CFG_GetWiFiSSID());
    poststr(request, "<label>WiFi password</label>");
    poststr(request, "<input name='pass' type='password' autocomplete='off'>");
    poststr(request, "<button type='submit'>Save &amp; Connect</button></form>");
    poststr(request, "<div class='hint'>The monitor restarts and joins your network. This setup network then disappears.</div>");
    poststr(request, "</body></html>");
    return 0;
}

static int JK_HttpWifiSave(http_request_t* request){
    char ssid[68], pass[68];
    int haveSsid = http_getArg(request->url, "ssid", ssid, sizeof(ssid));
    http_getArg(request->url, "pass", pass, sizeof(pass));
    http_setup(request, httpMimeTypeHTML);
    poststr(request, "<!DOCTYPE html><html><head><meta charset='utf-8'>");
    poststr(request, "<meta name='viewport' content='width=device-width,initial-scale=1'>");
    poststr(request, "<title>NZ Lithium</title><style>body{background:#000;color:#fff;font-family:system-ui,Arial,sans-serif;margin:0;padding:40px;text-align:center}.logo{color:#39FF14;font-weight:800;font-size:23px;letter-spacing:2px}p{color:#ccc;max-width:320px;margin:22px auto;line-height:1.5}</style></head><body>");
    poststr(request, "<div class='logo'>NZ LITHIUM</div>");
    if (!haveSsid || ssid[0] == 0){
        poststr(request, "<p>No network name was entered. Go back and enter your WiFi name.</p>");
        poststr(request, "</body></html>");
        return 0;
    }
    CFG_SetWiFiSSID(ssid);
    CFG_SetWiFiPass(pass);
    hprintf255(request, "<p>Saved. The monitor is restarting and will join <b style='color:#39FF14'>%s</b>.</p>", ssid);
    poststr(request, "<p>This setup network will disappear. Reconnect your phone to your home WiFi, then open the app.</p>");
    poststr(request, "</body></html>");
    ADDLOG_INFO(LOG_FEATURE_GENERAL, "JKBMS: wifi setup -> joining '%s', rebooting", ssid);
    RESET_ScheduleModuleReset(3);
    return 0;
}

// ===================================================================
// NZ Lithium BLE CONFIG service backend. Called from platforms/BL602/
// obk_ble.c (which can't include OpenBeken headers), so the logic that
// needs CFG_/HAL_/Main_ lives here. The per-device provisioning password
// is persisted in the unused-on-this-product MQTT-password config slot
// (persisted across reboot, and NOT exposed over HTTP).
// See dongle_ble_provisioning_contract_for_app.md.
// ===================================================================
extern void Main_ConnectToWiFiNow(void);
extern int  Main_HasWiFiConnected(void);

// Normalize a provisioning code: uppercase, drop spaces/dashes (Crockford-ish).
static void jk_normalize(char* d, const char* s, int cap){
    int n = 0;
    for (; *s && n < cap-1; s++){
        char c = *s;
        if (c >= 'a' && c <= 'z') c -= 32;
        if ((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9')) d[n++] = c;
    }
    d[n] = 0;
}

// Validate an app-supplied code against the stored per-device code.
int JK_BleCheckPass(const char* pw){
    const char* stored = CFG_GetMQTTPass();
    char a[40], b[40];
    if (!stored || !stored[0]) return 0;      // not provisioned -> deny all
    jk_normalize(a, pw, sizeof(a));
    jk_normalize(b, stored, sizeof(b));
    return (a[0] && strcmp(a, b) == 0) ? 1 : 0;
}

// Ensure this dongle has a per-device BLE login code. A flash wipes config, so on
// the first boot after a flash there is none - generate one with the BL602 hardware
// RNG, persist it (MQTT-pass slot), and PRINT it so the production tool captures it
// from the boot log (serial TX works; serial RX does not). Crockford Base32, 10 chars.
extern void bl_rand_stream(uint8_t *buf, int len);
void JK_EnsureProvisioned(void){
    static const char CB[] = "0123456789ABCDEFGHJKMNPQRSTVWXYZ";   // no I L O U
    const char *cur = CFG_GetMQTTPass();
    uint8_t rnd[10]; char code[11]; int i;
    // Treat OpenBeken's default mqtt_pass ("qqqqqqqqqq", set by CFG_SetDefaultConfig
    // after a config wipe / ROM flash) as UNPROVISIONED. It is non-empty, so without
    // this check it would block self-generation and every unit would ship with the
    // same known placeholder code. A real generated code is 10 UPPERCASE Crockford
    // chars, so it can never equal the lowercase default -> safe sentinel.
    if (cur && cur[0] && strcmp(cur, "qqqqqqqqqq") != 0) {   // already provisioned - keep it,
        ADDLOG_INFO(LOG_FEATURE_GENERAL, "NZL provisioning code: %s", cur);  // but print EVERY boot
        return;
    }
    bl_rand_stream(rnd, sizeof(rnd));
    for (i = 0; i < 10; i++) code[i] = CB[rnd[i] & 31];
    code[10] = 0;
    CFG_SetMQTTPass(code);
    ADDLOG_INFO(LOG_FEATURE_GENERAL, "NZL provisioning code: %s", code);
}

// Extract a string "key":"value" from a small flat JSON object.
static int jk_json_str(const char* json, const char* key, char* out, int cap){
    char pat[24];
    const char* p;
    int n;
    out[0] = 0;
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    p = strstr(json, pat);
    if (!p) return 0;
    p += strlen(pat);
    while (*p && *p != ':') p++;
    if (*p != ':') return 0;
    p++;
    while (*p == ' ' || *p == '\t') p++;
    if (*p != '"') return 0;
    p++;
    n = 0;
    while (*p && *p != '"' && n < cap-1){
        if (*p == '\\' && p[1]) p++;
        out[n++] = *p++;
    }
    out[n] = 0;
    return n;
}

void JK_BleApplyWifiJson(const char* json){
    char ssid[48], pass[72];
    if (!jk_json_str(json, "ssid", ssid, sizeof(ssid))) return;
    jk_json_str(json, "password", pass, sizeof(pass));
    CFG_SetWiFiSSID(ssid);
    CFG_SetWiFiPass(pass);
    // Reboot to join - do NOT live-connect. A live WiFi connect
    // (Main_ConnectToWiFiNow) while the BLE link is up destabilizes the combined
    // WiFi+BLE stack on BL602: the stack hangs, the software watchdog fires, BLE
    // drops, and the app reports a connect failure/timeout. A power cycle then
    // boots straight into station mode and joins perfectly - so we do exactly
    // that automatically. Config is flushed before the reset; the app should
    // expect a brief BLE drop then auto-reconnect (it already does after a manual
    // power cycle). ~2s delay lets the BLE write ack first.
    ADDLOG_INFO(LOG_FEATURE_GENERAL, "JKBMS: BLE set wifi '%s', rebooting to join", ssid);
    RESET_ScheduleModuleReset(2);
}

void JK_BleForgetWifi(void){
    CFG_SetWiFiSSID("");
    CFG_SetWiFiPass("");
    ADDLOG_INFO(LOG_FEATURE_GENERAL, "JKBMS: BLE forget wifi");
    HAL_DisconnectFromWifi();
}

extern void OBK_BLE_SetName(const char *name);

static int jk_has_nzlfp(const char *s){
    char low[48]; int i = 0;
    for (; s[i] && i < (int)sizeof(low) - 1; i++){
        char c = s[i]; if (c >= 'A' && c <= 'Z') c += 32; low[i] = c;
    }
    low[i] = 0;
    return strstr(low, "nzlfp") != NULL;
}

// Effective BLE/app name - ALWAYS carries the NzLfp prefix so the app always
// finds it (its scan filters on 'nzlfp'). Default is unique per dongle: NzLfp-<MAC4>.
static void jk_effective_name(char *out, int cap){
    const char *nm = CFG_GetShortDeviceName();
    if (nm && nm[0] && jk_has_nzlfp(nm)){
        snprintf(out, cap, "%s", nm);                 // already prefixed - keep as-is
    } else if (nm && nm[0] && strncmp(nm, "obl", 3) != 0 && strncmp(nm, "bl602", 5) != 0){
        snprintf(out, cap, "NzLfp %s", nm);           // custom name -> prepend prefix
    } else {
        char mac[32], hex[16]; int k = 0; const char *p;
        HAL_GetMACStr(mac);                            // OBK default -> NzLfp-<last4 MAC>
        for (p = mac; *p && k < 12; p++){
            char c = *p;
            if (c == ':') continue;
            if (c >= 'a' && c <= 'z') c -= 32;
            hex[k++] = c;
        }
        hex[k] = 0;
        snprintf(out, cap, "NzLfp-%s", (k >= 4) ? hex + k - 4 : hex);
    }
}

// AP SSID for the "direct to phone" hotspot: NZLFP-<last4 MAC> (uppercase).
static void jk_ap_ssid(char *out, int cap){
    char mac[32], hex[16]; int k = 0; const char *p;
    HAL_GetMACStr(mac);
    for (p = mac; *p && k < 12; p++){
        char c = *p;
        if (c == ':') continue;
        if (c >= 'a' && c <= 'z') c -= 32;
        hex[k++] = c;
    }
    hex[k] = 0;
    snprintf(out, cap, "NZLFP-%s", (k >= 4) ? hex + k - 4 : hex);
}

#ifdef PLATFORM_BL602
extern int  HAL_SetupWiFiAccessPointWithKey(const char* ssid, const char* key);
extern void NZL_SetBootToAP(int on);
#endif

// Params for the boot-time keyed SoftAP (consumed by user_main at boot when the
// one-shot flag is set). Returns 1 with ssid+key filled if a valid >=8 char
// per-device code exists, else 0. SSID NZLFP-<MAC4>, key = the BLE code.
int JK_GetDirectApParams(char *ssid, int sc, char *key, int kc){
    const char *k = CFG_GetMQTTPass();
    if (!k || strlen(k) < 8) return 0;
    jk_ap_ssid(ssid, sc);
    strncpy(key, k, kc - 1);
    key[kc - 1] = 0;
    return 1;
}

// "Direct to phone" (A107): on-demand WPA2 SoftAP so a phone reads the pack with
// no router. SSID NZLFP-<MAC4>, key = the per-device BLE code (serves /nzl/* on
// 192.168.4.1). Rather than switch WiFi mode live (that leaves the SoftAP's
// association path half-initialised - it beacons but rejects joins), we set a
// one-shot flag and reboot: the boot path brings the keyed AP up from a clean
// stack. on=1 -> flag + reboot into AP; on=0 -> clear flag + reboot into STA
// (router creds kept). Self-healing: any later power cycle returns to STA.
void JK_BleDirectAP(int on){
#ifdef PLATFORM_BL602
    if (on){
        const char *key = CFG_GetMQTTPass();
        if (!key || strlen(key) < 8){
            ADDLOG_INFO(LOG_FEATURE_GENERAL, "JKBMS: direct-AP needs a >=8 char code; abort");
            return;
        }
        ADDLOG_INFO(LOG_FEATURE_GENERAL, "JKBMS: direct-AP on -> reboot into keyed AP");
        NZL_SetBootToAP(1);
    } else {
        ADDLOG_INFO(LOG_FEATURE_GENERAL, "JKBMS: direct-AP off -> reboot to STA");
        NZL_SetBootToAP(0);
    }
    RESET_ScheduleModuleReset(2);
#else
    (void)on;
#endif
}

// Apply the stored/default name to the BLE advertisement (boot + after a rename).
void JK_ApplyBleName(void){
    char eff[40];
    jk_effective_name(eff, sizeof(eff));
    OBK_BLE_SetName(eff);
}

void JK_BleSetNameJson(const char* json){
    char name[40];
    if (jk_json_str(json, "name", name, sizeof(name)) <= 0) return;
    CFG_SetShortDeviceName(name);   // persist the raw customer name
    JK_ApplyBleName();              // re-derive + apply the NzLfp-prefixed BLE name, live
}

int JK_BleBuildStatus(char* out, int cap, int authed){
    char mac[32];
    int ap, conn, r;
    char bridge[96];
    HAL_GetMACStr(mac);
    ap   = Main_IsOpenAccessPointMode();
    conn = Main_HasWiFiConnected();
    char apssid[24];
    jk_ap_ssid(apssid, sizeof(apssid));
    // bridge fields FIRST (right after mac/name) so if this JSON is ever clipped at
    // the BLE MTU the app still sees them and shows the adopt UI instead of
    // mis-classifying the dongle as "Hardwired".
#if defined(NZL_BLE_BRIDGE)
    snprintf(bridge, sizeof(bridge), "\"bridge\":true,\"pack\":\"%s\",\"linked\":%s,",
             JK_BRIDGE_MAC_SLOT_GET(), g_bridgeLocked ? "true" : "false");
#else
    bridge[0] = 0;
#endif
    r = snprintf(out, cap,
        "{\"mac\":\"%s\",\"name\":\"%s\",%s\"fw\":\"1.0\",\"mode\":\"%s\","
        "\"sta_ip\":\"%s\",\"ap_ssid\":\"%s\",\"ap_ip\":\"192.168.4.1\","
        "\"rssi\":%i,\"bms\":%s,\"authed\":%s}",
        mac, CFG_GetShortDeviceName(), bridge,
        ap ? "ap" : (conn ? "sta" : "none"),
        (conn && !ap) ? HAL_GetMyIPString() : "",
        apssid,
        HAL_GetWifiStrength(),
        g_valid ? "true" : "false",
        authed ? "true" : "false");
    if (r < 0) return 0;
    if (r >= cap) r = cap - 1;   // snprintf returns would-be length; clamp to written
    return r;
}

// NZLpass <code> - production tool writes the per-device BLE provisioning code.
static commandResult_t CMD_NZLpass(const void* context, const char* cmd, const char* args, int cmdFlags){
    Tokenizer_TokenizeString(args, 0);
    if (Tokenizer_GetArgsCount() < 1) return CMD_RES_NOT_ENOUGH_ARGUMENTS;
    CFG_SetMQTTPass(Tokenizer_GetArg(0));
    ADDLOG_INFO(LOG_FEATURE_GENERAL, "JKBMS: BLE provisioning code set (%i chars)",
                (int)strlen(Tokenizer_GetArg(0)));
    return CMD_RES_OK;
}

int JK_BuildBleCellInfoFrame(unsigned char* f);   /* defined below */

// GET /nzl/frame - the exact BLE JK02 cell-info frame as 600-char lowercase hex
// (text/plain). The app (jk_frame_decoder.dart) runs the SAME decoder it uses over
// BLE, so this is byte-for-byte the BLE frame. EMPTY body when there's no live
// data (never fabricated - JK_BuildBleCellInfoFrame returns 0).
static const char JK_HEXD[] = "0123456789abcdef";
static void JK_PostHex(http_request_t* request, const unsigned char* src, int len){
    char hex[61];
    int i, j;
    for (i = 0; i < len; i += 30){
        for (j = 0; j < 30 && i + j < len; j++){
            hex[j*2]   = JK_HEXD[(src[i+j] >> 4) & 0xF];
            hex[j*2+1] = JK_HEXD[src[i+j] & 0xF];
        }
        hex[j*2] = 0;
        poststr(request, hex);
    }
}

#if defined(NZL_BLE_BRIDGE)
// Snapshot the latest raw frame under the seqlock so a half-written buffer is never
// served. which: 0x02 = cell (g_bleCell), 0x03 = devinfo (g_bleDev). Returns the
// snapshot length (0 if none, or if a writer kept winning the race for 8 tries).
static int JK_SnapFrame(unsigned char which, unsigned char *dst){
    int tries;
    for (tries = 0; tries < 8; tries++){
        unsigned s1 = g_bleSeq;
        int len;
        if (s1 & 1u) continue;                              // write in progress
        JK_CBAR();
        if (which == 0x02){ len = g_bleCellLen; if (len > 0) memcpy(dst, g_bleCell, len); }
        else              { len = g_bleDevLen;  if (len > 0) memcpy(dst, g_bleDev,  len); }
        JK_CBAR();
        if (g_bleSeq == s1) return len;                     // stable read
    }
    return 0;
}
#endif

static int JK_HttpFrame(http_request_t* request){
    http_setup(request, httpMimeTypeText);
#if defined(NZL_BLE_BRIDGE)
    // Bridge mode: serve the REAL BMS 0x96 frame verbatim so the app's own JK
    // decoder (via /nzl/devinfo for the variant) is authoritative. Empty until live.
    if (g_valid){
        unsigned char snap[300];
        int len = JK_SnapFrame(0x02, snap);
        if (len > 0) JK_PostHex(request, snap, len);
    }
    return 0;
#else
    {
        unsigned char frame[300];
        if (!JK_BuildBleCellInfoFrame(frame)) return 0;   // no live data -> empty body
        JK_PostHex(request, frame, 300);
    }
    return 0;
#endif
}

#if defined(NZL_BLE_BRIDGE)
// GET /nzl/devinfo - the real BMS 0x97 device-info frame, verbatim hex. The app
// reads this once to pick the JK decoder variant (24S/32S), exactly as it does
// over direct BLE (0x97 then 0x96). Empty body until a devinfo frame has arrived.
static int JK_HttpDevInfo(http_request_t* request){
    unsigned char snap[300];
    int len;
    http_setup(request, httpMimeTypeText);
    len = JK_SnapFrame(0x03, snap);
    if (len > 0){ JK_PostHex(request, snap, len); }
    return 0;
}
#endif

// GET /nzl/id - identity/status JSON (mirrors the BLE Status characteristic).
static int JK_HttpId(http_request_t* request){
    char mac[32]; HAL_GetMACStr(mac);
    int ap = Main_IsOpenAccessPointMode();
    http_setup(request, httpMimeTypeJson);
    hprintf255(request, "{\"name\":\"%s\",\"serial\":\"%s\",\"fw\":\"1.0\",",
               CFG_GetShortDeviceName(), mac);
    hprintf255(request, "\"mode\":\"%s\",\"sta_ip\":\"%s\",\"ap_ip\":\"192.168.4.1\",",
               ap ? "ap" : "sta", ap ? "" : HAL_GetMyIPString());
    hprintf255(request, "\"rssi\":%i,\"bms\":%s,\"mac\":\"%s\"",
               HAL_GetWifiStrength(), g_valid ? "true" : "false", mac);
#if defined(NZL_BLE_BRIDGE)
    // bridge mode: adopted pack, link state, and link-stability counters (drop monitor)
    {
        unsigned cn=0, dr=0, fr=0, up=0, rn=0, rb=0, lr=0, lu=0;
        OBK_BLE_Central_Stats(&cn, &dr, &fr, &up, &rn, &rb, &lr, &lu);
        hprintf255(request, ",\"bridge\":true,\"pack\":\"%s\",\"linked\":%s",
                   JK_BRIDGE_MAC_SLOT_GET(), g_bridgeLocked ? "true" : "false");
        hprintf255(request, ",\"connects\":%u,\"drops\":%u,\"frames\":%u,\"linkUpSec\":%u,\"rxnotify\":%u,\"rxbytes\":%u,\"lastReason\":%u,\"lastUpSec\":%u",
                   cn, dr, fr, up, rn, rb, lr, lu);
    }
#endif
    poststr(request, "}");
    return 0;
}

// ES0 config/reset button: wired to GPIO12 (schematic: USB conn pin4 "ES0 GPIO12"),
// shorts to GND when pressed. Hold >=6s -> clear WiFi -> reboot into provisioning
// (matches the stock module's "ES0 配网控制, 拉低6秒以上"). Baked into firmware so
// it works on every unit regardless of config (a ROM flash can't wipe it).
#define JK_ES0_PIN        12
#define JK_ES0_HOLD_TICKS 240   // ~6s at the ~25ms quick tick

void JK_UART_Init(void){
    UART_InitUARTEx(JK_UART_PORT, g_baud, 0, false);
    UART_InitReceiveRingBufferEx(JK_UART_PORT, JK_RXBUF);
    HAL_PIN_Setup_Input_Pullup(JK_ES0_PIN);   // ES0 reset button (active low)
#if defined(NZL_BLE_BRIDGE)
    // SAFETY MIGRATION: this product never uses MQTT. An earlier firmware stored the
    // adopted pack MAC in the MQTT-HOST slot, which makes the MQTT client hammer a
    // MAC-shaped "host" and crash WiFi under load. Move any legacy MAC out of the host
    // slot into the username slot, then force the host EMPTY so MQTT can never start.
    {
        const char *legacy = CFG_GetMQTTHost();
        if (legacy && legacy[0]) {
            const char *uname = CFG_GetMQTTUserName();
            if (!uname || !uname[0]) CFG_SetMQTTUserName(legacy);  // preserve the adopted pack
            CFG_SetMQTTHost("");                                   // kill the bogus MQTT target
            ADDLOG_INFO(LOG_FEATURE_GENERAL, "JKBMS: migrated adopted MAC off MQTT-host slot");
        }
    }
#endif
    CMD_RegisterCommand("JKaddr", CMD_JKaddr, NULL);
    CMD_RegisterCommand("JKbaud", CMD_JKbaud, NULL);
    CMD_RegisterCommand("JKsend", CMD_JKsend, NULL);
    CMD_RegisterCommand("JKwifi", CMD_JKwifi, NULL);         // ap / lan mode switch
    CMD_RegisterCommand("NZLpass", CMD_NZLpass, NULL);       // set per-device BLE provisioning code
    // NOTE: /api/ is reserved by OpenBeken's REST interface (registered at boot,
    // prefix-matched first), so our endpoints live under /nzl/ instead. The app
    // (gateway_service.dart) is pointed at these same paths.
    HTTP_RegisterCallback("/nzl/status", HTTP_GET, JK_HttpStatus, 0); // app: liveness probe
    HTTP_RegisterCallback("/nzl/data",   HTTP_GET, JK_HttpData,   0); // app: battery data
    HTTP_RegisterCallback("/nzl/frame",  HTTP_GET, JK_HttpFrame,  0); // app: live JK frame (hex)
#if defined(NZL_BLE_BRIDGE)
    HTTP_RegisterCallback("/nzl/devinfo",   HTTP_GET, JK_HttpDevInfo,  0); // app: real 0x97 (bridge)
    HTTP_RegisterCallback("/nzl/bmsscan",   HTTP_GET, JK_HttpBmsScan,  0); // app: scan for packs
    HTTP_RegisterCallback("/nzl/bmsadopt",  HTTP_GET, JK_HttpBmsAdopt, 0); // app: link to a pack
    HTTP_RegisterCallback("/nzl/bmsforget", HTTP_GET, JK_HttpBmsForget,0); // app: drop the pack
    HTTP_RegisterCallback("/nzl/bmsdbg",    HTTP_GET, JK_HttpBmsDbg,   0); // dev: GATT diagnostics
#endif
    HTTP_RegisterCallback("/nzl/id",     HTTP_GET, JK_HttpId,     0); // app: identity/status JSON
    HTTP_RegisterCallback("/wifi/save",  HTTP_GET, JK_HttpWifiSave, 0); // must register before /wifi (prefix match)
    HTTP_RegisterCallback("/wifi",       HTTP_GET, JK_HttpWifiPage, 0); // branded WiFi setup page
    JK_ApplyBleName();   // force the NzLfp-prefixed BLE name (unique default per dongle)
    ADDLOG_INFO(LOG_FEATURE_GENERAL, "JKBMS started on BK_UART_2 (P0 tx / P1 rx) @ %i", g_baud);
}

// Read + parse whatever reply is waiting; update the live snapshot + stats.
// No OS/delay calls - safe to run from the quick tick.
static void JK_PollRead(void){
    g_polls++;

    // snapshot what arrived since the last request, before touching the buffer
    g_rxSeen = UART_GetDataSizeEx(JK_UART_PORT);
    if (g_rxSeen > g_rxMax) g_rxMax = g_rxSeen;
    {
        int n = g_rxSeen > 28 ? 28 : g_rxSeen;
        int used = 0;
        g_rawHex[0] = 0;
        for (int i = 0; i < n && used < (int)sizeof(g_rawHex) - 4; i++)
            used += snprintf(g_rawHex + used, sizeof(g_rawHex) - used, "%02X ", UART_GetByteEx(JK_UART_PORT, i));
    }

    {
        bool good = jk_try_parse();
        if (good) g_ok++; else g_bad++;
        g_hist[g_histPos] = good ? 1 : 0;
        g_histPos = (g_histPos + 1) % JK_HIST;
        if (g_histLen < JK_HIST) g_histLen++;
    }

    // drop anything we could not make sense of, so the next reply starts clean
    {
        int left = UART_GetDataSizeEx(JK_UART_PORT);
        if (left > 0) UART_ConsumeBytesEx(JK_UART_PORT, left);
    }
}

// Re-init the UART (defensive) and send a fresh Modbus request. No OS/delay.
static void JK_PollSend(void){
    UART_InitUARTEx(JK_UART_PORT, g_baud, 0, false);
    jk_send_request();
}

// The quick tick fires ~every 25ms (QUICK_TMR_DURATION). We run a ~5Hz
// request/response cycle: send at tick 1, read the reply ~75ms later (tick 4,
// the ~199-byte Modbus answer is well in by then), idle to ~200ms, repeat. This
// keeps the live snapshot fresh to ~200ms instead of up to ~2s (the old 1Hz
// poll that also parsed the reply on the NEXT second). That ~2s staleness - not
// the BLE/WiFi transport - was why current lagged ~10s and read 0A.
void JK_RunQuickTick(void){
    // ES0 (GPIO12) hold-to-reset: held low >=6s -> clear WiFi, reboot to provisioning.
    static int es0_low = 0, es0_fired = 0;
    if (HAL_PIN_ReadDigitalInput(JK_ES0_PIN) == 0) {       // pressed (active low)
        if (!es0_fired && ++es0_low >= JK_ES0_HOLD_TICKS) {
            es0_fired = 1;
            ADDLOG_INFO(LOG_FEATURE_GENERAL, "JKBMS: ES0 held 6s - clearing WiFi, rebooting to provisioning");
            CFG_SetWiFiSSID("");
            CFG_SetWiFiPass("");
#if defined(NZL_BLE_BRIDGE)
            JK_BRIDGE_MAC_SLOT_SET("");   // also drop the adopted pack (NOT the dev code)
#endif
            RESET_ScheduleModuleReset(2);
        }
    } else {
        es0_low = 0; es0_fired = 0;                        // released -> re-arm
    }

    // JK Modbus poll state machine (~5Hz). In bridge mode the data source is the
    // BMS's own BLE (obk_ble_central.c -> JK_OnBleFrame), so the wired poll is
    // disabled - but kept compiled/referenced (no dead-code warnings) and gated
    // at runtime by this build-constant.
#if defined(NZL_BLE_BRIDGE)
    const int bridge = 1;
#else
    const int bridge = 0;
#endif
    if (!bridge) {
        static int tick = 0;
        tick++;
        switch (tick) {
            case 1: JK_PollSend(); break;   // send request
            case 4: JK_PollRead(); break;   // ~75ms later: parse the reply (same cycle)
            case 8: tick = 0;     break;    // ~200ms cycle -> ~5Hz
        }
    }
}

// Polling now runs from JK_RunQuickTick (~5Hz). Kept for the driver framework.
void JK_UART_RunEverySecond(void){
}

// ---- BLE clone frame (Phase 3) -----------------------------------------
// Build the 300-byte JK02 cell-info frame (type 0x02) that the NZ Lithium app's
// BLE parser expects (nzlithium_app lib/services/bms_protocol.dart), from the
// live Modbus snapshot. The BLE peripheral (platforms/BL602/obk_ble.c) serves
// this on the JK GATT (service FFE0 / char FFE1) so the app connects to the
// dongle as if it were the BMS. Little-endian throughout. Returns 1 if g_valid.
// Offsets below match the app's ACTUAL decoder (ble_service.dart _decodeCellInfo,
// ESPHome-derived), JK02_24S layout = dataOffset 0 (the app defaults to 24S since
// we don't answer 0x97 device-info). NOT the bms_protocol.dart constants.
// Temps are raw = C*10 (app does /10, NO +2731 Kelvin offset here).
int JK_BuildBleCellInfoFrame(unsigned char* f /* [300] */){
    int i, sum;
    uint16_t cellmv[MAX_CELLS];
    int soc, chg, dsg;
    uint32_t remain_mah, full_mah, pack_mv, cycles;
    int32_t cur_ma;
    int16_t t1, t2, tm;   // raw = C*10

    if (g_valid){
        for (i=0;i<MAX_CELLS;i++) cellmv[i]=g_cellMv[i];
        soc=g_soc;
        remain_mah=(uint32_t)(g_remainAh*1000.0f);
        full_mah  =(uint32_t)(g_designAh*1000.0f);
        pack_mv   =(uint32_t)(g_packV*1000.0f);
        cur_ma    =(int32_t)(g_packA*1000.0f);
        cycles=g_cycles;
        t1=(int16_t)(g_tB1*10.0f); t2=(int16_t)(g_tB2*10.0f); tm=(int16_t)(g_tMos*10.0f);
        chg=g_chgMos; dsg=g_dsgMos;
    } else {
        // No live Modbus data (BMS not wired, or not answering yet). DO NOT
        // fabricate anything - fake telemetry on a customer unit is dangerous.
        // Emit an all-zero frame (the app rejects it: empty cells fail its
        // 2.0-4.5V sanity check) and return 0 so callers skip sending entirely.
        memset(f, 0, 300);
        f[0]=0x55; f[1]=0xAA; f[2]=0xEB; f[3]=0x90; f[4]=0x02;   // SOF + type 0x02
        { int s=0, k; for (k=0;k<299;k++) s += f[k]; f[299]=(byte)(s & 0xFF); }
        return 0;
    }

    memset(f, 0, 300);
    f[0]=0x55; f[1]=0xAA; f[2]=0xEB; f[3]=0x90; f[4]=0x02;   // SOF + type 0x02
    for (i=0;i<MAX_CELLS;i++){                               // cells @6 : LE mV each
        f[6+i*2]   = (byte)(cellmv[i] & 0xFF);
        f[6+i*2+1] = (byte)((cellmv[i] >> 8) & 0xFF);
    }
    f[118]=(byte)pack_mv; f[119]=(byte)(pack_mv>>8);         // pack mV @118 (u32le)
    f[120]=(byte)(pack_mv>>16); f[121]=(byte)(pack_mv>>24);
    f[126]=(byte)cur_ma; f[127]=(byte)(cur_ma>>8);           // current mA @126 (i32le)
    f[128]=(byte)(cur_ma>>16); f[129]=(byte)(cur_ma>>24);
    f[130]=(byte)t1; f[131]=(byte)(t1>>8);                   // battery temp1 @130 (i16le /10)
    f[132]=(byte)t2; f[133]=(byte)(t2>>8);                   // battery temp2 @132
    f[134]=(byte)tm; f[135]=(byte)(tm>>8);                   // MOS temp @134
    // errorBits @136-137 (big-endian) left 0 = no alarms
    f[141]=(byte)soc;                                        // SOC @141
    f[142]=(byte)remain_mah; f[143]=(byte)(remain_mah>>8);   // remaining mAh @142 (u32le)
    f[144]=(byte)(remain_mah>>16); f[145]=(byte)(remain_mah>>24);
    f[146]=(byte)full_mah; f[147]=(byte)(full_mah>>8);       // full cap mAh @146 (u32le)
    f[148]=(byte)(full_mah>>16); f[149]=(byte)(full_mah>>24);
    f[150]=(byte)cycles; f[151]=(byte)(cycles>>8);           // cycles @150 (u32le)
    f[152]=(byte)(cycles>>16); f[153]=(byte)(cycles>>24);
    f[166]=(byte)(chg?1:0);                                  // charge MOS @166
    f[167]=(byte)(dsg?1:0);                                  // discharge MOS @167
    // emergency countdown @186 left 0
    sum=0; for(i=0;i<299;i++) sum += f[i];                   // checksum @299
    f[299]=(byte)(sum & 0xFF);
    return g_valid ? 1 : 0;
}

void JK_AppendInformationToHTTPIndexPage(http_request_t* request, int bPreState){
    if (bPreState) return;
    hprintf255(request, "<h4>JK BMS gateway</h4>");
    {
        int rec = 0, i;
        for (i = 0; i < g_histLen; i++) rec += g_hist[i];
        hprintf255(request, "<h5>link: <b>%s</b> &middot; last %i polls: <b>%i ok</b></h5>",
                   g_lastErr, g_histLen, rec);
    }
    hprintf255(request, "<h5>since boot: %u polls &middot; %u ok &middot; %u bad</h5>",
               (unsigned int)g_polls, (unsigned int)g_ok, (unsigned int)g_bad);
    hprintf255(request, "<h5>rx: %i bytes now, %i peak &middot; addr %i &middot; %i baud &middot; UART2 P0tx/P1rx</h5>",
               g_rxSeen, g_rxMax, g_slave, g_baud);
    if (g_rxMax == 0)
        hprintf255(request, "<h5>nothing has ever arrived - check P1 is on the BMS TX (P4 pin 3) and GND is common</h5>");
    else
        hprintf255(request, "<h5>raw: %s</h5>", g_rawHex);
    if (!g_valid){ hprintf255(request, "<h5>no valid battery data yet</h5>"); return; }
    hprintf255(request, "<h5>Pack: <b>%.2f V</b> &nbsp; <b>%.2f A</b> &nbsp; %.0f W</h5>",
               g_packV, g_packA, g_powerW);
    hprintf255(request, "<h5>SOC %i%% &middot; SOH %i%% &middot; %.1f / %.1f Ah &middot; %u cyc</h5>",
               g_soc, g_soh, g_remainAh, g_designAh, (unsigned int)g_cycles);
    hprintf255(request, "<h5>Cells %i &middot; avg %.3f V &middot; delta %.0f mV</h5>",
               g_cells, g_avgV, g_deltaV * 1000.0f);
    if (g_cells){
        int c;
        hprintf255(request, "<h5>mV: ");
        for (c = 0; c < MAX_CELLS; c++){
            if (!g_cellMv[c]) continue;
            if (c == g_cellMaxIdx)      hprintf255(request, "<b>%i</b>(hi) ", g_cellMv[c]);
            else if (c == g_cellMinIdx) hprintf255(request, "<b>%i</b>(lo) ", g_cellMv[c]);
            else                        hprintf255(request, "%i ", g_cellMv[c]);
        }
        hprintf255(request, "</h5>");
    }
    hprintf255(request, "<h5>Temps MOS %.1f / %.1f / %.1f C &middot; MOS chg %s dsg %s</h5>",
               g_tMos, g_tB1, g_tB2, g_chgMos ? "ON" : "off", g_dsgMos ? "ON" : "off");
    if (g_alarms) hprintf255(request, "<h5>alarm word 0x%08X</h5>", (unsigned int)g_alarms);
}

#endif // ENABLE_DRIVER_JKBMS
