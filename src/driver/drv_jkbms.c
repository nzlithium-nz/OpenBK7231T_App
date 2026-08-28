// JK BMS gateway driver for OpenBeken (Beken BK7238, salvaged DALY dongle).
// -------------------------------------------------------------------------
// Reads a JK BMS over its wired GPS/TTL port, which speaks MODBUS RTU
// (NOT the BLE AA55 protocol): slave 1, 115200 8N1, function 0x03,
// live block @ 0x1200 (110 regs = 220 bytes), values BIG-ENDIAN.
// Register map bench-verified in the nzl_display project.
//
// UART: uses BK_UART_2 (UART_PORT_INDEX_1 = RX2/TX2 = GPIO0/1) so the log
// UART (UART1/GPIO10-11) is left alone. Start with:  startDriver JKBMS
#include "../obk_config.h"

#if ENABLE_DRIVER_JKBMS

#include "../new_common.h"
#include "../new_cfg.h"
#include "../new_pins.h"
#include "../cmnds/cmd_public.h"
#include "../httpserver/new_http.h"
#include "../logging/logging.h"
#include "drv_uart.h"
#include "drv_jkbms.h"

#define JK_UART_PORT      UART_PORT_INDEX_1   // BK_UART_2, GPIO0/1
#define JK_BAUD           115200
#define JK_SLAVE          1
#define JK_FN_READ        0x03
#define JK_REG_LIVE       0x1200
#define JK_LIVE_REGS      110      // 220 bytes
#define JK_LIVE_BYTES     220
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

// decoded snapshot for the HTTP page
static bool     g_valid = false;
static uint32_t g_polls = 0, g_ok = 0, g_bad = 0;
static float    g_packV, g_packA, g_powerW;
static int      g_soc, g_soh, g_cells;
static float    g_avgV, g_deltaV, g_tMos, g_tB1, g_tB2, g_remainAh, g_designAh;
static uint32_t g_cycles, g_alarms;
static int      g_chgMos, g_dsgMos;
static uint16_t g_cellMv[MAX_CELLS];
static char     g_lastErr[24] = "startup";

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
    int good = 0; float mn = 99, mx = 0;
    for (int c = 0; c < MAX_CELLS; c++){
        uint16_t mv = rdU16(p + LV_CELL_BASE + c*2);
        if (!(mask & (1UL << c)) || mv < 1000 || mv > 4600){ g_cellMv[c] = 0; continue; }
        g_cellMv[c] = mv; good++;
        float v = mv / 1000.0f; if (v < mn) mn = v; if (v > mx) mx = v;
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
    CHANNEL_Set(1, g_soc, 0);                          // SOC %
    CHANNEL_Set(2, (int)(g_packV * 100.0f + 0.5f), 0); // pack centivolts
    CHANNEL_Set(3, (int)(g_packA * 100.0f), 0);        // current centiamps (signed)
    CHANNEL_Set(4, (int)g_powerW, 0);                  // power W
    CHANNEL_Set(5, (int)(g_deltaV * 1000.0f + 0.5f), 0); // cell delta mV
}

static bool jk_try_parse(void){
    int cs = UART_GetDataSizeEx(JK_UART_PORT);
    if (cs < 5) return false;
    // resync to our slave address
    while (cs > 0 && UART_GetByteEx(JK_UART_PORT, 0) != JK_SLAVE){
        UART_ConsumeBytesEx(JK_UART_PORT, 1); cs--;
    }
    if (cs < 3) return false;
    byte fn = UART_GetByteEx(JK_UART_PORT, 1);
    if (fn & 0x80){ UART_ConsumeBytesEx(JK_UART_PORT, cs); strcpy(g_lastErr, "modbus exception"); return false; }
    if (fn != JK_FN_READ){ UART_ConsumeBytesEx(JK_UART_PORT, 1); return false; }
    byte nb = UART_GetByteEx(JK_UART_PORT, 2);
    int total = 3 + nb + 2;
    if (cs < total) return false;                 // wait for the rest
    static byte buf[JK_RXBUF];
    if (total > (int)sizeof(buf)){ UART_ConsumeBytesEx(JK_UART_PORT, cs); return false; }
    for (int i = 0; i < total; i++) buf[i] = UART_GetByteEx(JK_UART_PORT, i);
    UART_ConsumeBytesEx(JK_UART_PORT, total);
    uint16_t got = buf[3+nb] | (buf[4+nb] << 8);
    if (got != jk_crc16(buf, 3+nb)){ strcpy(g_lastErr, "CRC mismatch"); return false; }
    if (nb < 0xC2){ strcpy(g_lastErr, "short block"); return false; }
    jk_decode(buf + 3);
    strcpy(g_lastErr, "ok");
    return true;
}

static void jk_send_request(void){
    byte req[8];
    req[0] = JK_SLAVE; req[1] = JK_FN_READ;
    req[2] = JK_REG_LIVE >> 8; req[3] = JK_REG_LIVE & 0xFF;
    req[4] = JK_LIVE_REGS >> 8; req[5] = JK_LIVE_REGS & 0xFF;
    uint16_t c = jk_crc16(req, 6);
    req[6] = c & 0xFF; req[7] = c >> 8;
    for (int i = 0; i < 8; i++) UART_SendByteEx(JK_UART_PORT, req[i]);
}

void JK_UART_Init(void){
    UART_InitUARTEx(JK_UART_PORT, JK_BAUD, 0, false);
    UART_InitReceiveRingBufferEx(JK_UART_PORT, JK_RXBUF);
    ADDLOG_INFO(LOG_FEATURE_GENERAL, "JKBMS driver started on BK_UART_2 (GPIO0/1) @ %i", JK_BAUD);
}

void JK_UART_RunEverySecond(void){
    g_polls++;
    if (jk_try_parse()) g_ok++; else g_bad++;
    // keep the port set up, then poll again
    UART_InitUARTEx(JK_UART_PORT, JK_BAUD, 0, false);
    jk_send_request();
}

void JK_AppendInformationToHTTPIndexPage(http_request_t* request, int bPreState){
    if (bPreState) return;
    hprintf255(request, "<h4>JK BMS gateway</h4>");
    hprintf255(request, "<h5>link: %s &middot; polls %u &middot; ok %u &middot; bad %u</h5>",
               g_lastErr, g_polls, g_ok, g_bad);
    if (!g_valid){ hprintf255(request, "<h5>no valid battery data yet</h5>"); return; }
    hprintf255(request, "<h5>Pack: <b>%.2f V</b> &nbsp; <b>%.2f A</b> &nbsp; %.0f W</h5>",
               g_packV, g_packA, g_powerW);
    hprintf255(request, "<h5>SOC %i%% &middot; SOH %i%% &middot; %.1f / %.1f Ah &middot; %u cyc</h5>",
               g_soc, g_soh, g_remainAh, g_designAh, g_cycles);
    hprintf255(request, "<h5>Cells %i &middot; avg %.3f V &middot; delta %.0f mV</h5>",
               g_cells, g_avgV, g_deltaV * 1000.0f);
    hprintf255(request, "<h5>Temps MOS %.1f / %.1f / %.1f C &middot; MOS chg %s dsg %s</h5>",
               g_tMos, g_tB1, g_tB2, g_chgMos ? "ON" : "off", g_dsgMos ? "ON" : "off");
    if (g_alarms) hprintf255(request, "<h5 style='color:red'>alarm word 0x%08X</h5>", g_alarms);
}

#endif // ENABLE_DRIVER_JKBMS
