# BL602 dongle — BLE-central bridge for un-wireable packs (Mode A)

**Branch:** `ble-central-bridge` (off `jkbms` @ c3095c9, the current shipping model).
**Goal:** let the dongle read a JK BMS **over the BMS's own BLE** (dongle = BLE *central*),
then serve that data to the NZ Lithium app **over WiFi** via the existing `/nzl/*`
endpoints. For older packs we cannot wire into the GPS/UART port.

This is **Mode A** — the reliable architecture agreed with the user:

```
   JK BMS  ──BLE(FFE0/FFE1)──►  DONGLE (central)  ──WiFi(/nzl/*)──►  NZ Lithium app
   (weak internal radio)        (sits ON the pack:               (long, robust link)
                                 short, strong BLE hop)
```

Only **one** BLE link is ever held (to the pack). The app link is WiFi. This
deliberately avoids stacking a second BLE connection onto the same single radio —
that (BLE+BLE+WiFi contention) is the main cause of the dropouts seen on hobby
ESP32 bridges, and we are not doing it here. Mode B (simultaneous BLE-to-app) is a
possible future fallback, documented separately, not built here.

---

## Why this is low-risk to the shipping product

* It is on its own branch. The BL602 CI (`.github/workflows/nzl-jkbms-bl602.yaml`)
  builds **only** on push to `jkbms`, so this branch never rebuilds or republishes
  the `jkbms-bl602-latest` release the production flasher pulls.
* Every change is gated behind the build flag **`NZL_BLE_BRIDGE`**. With the flag
  off (the default), the firmware is byte-for-byte the shipping wired model: the
  central module is not compiled, central/observer roles are not enabled, and the
  Modbus poll runs exactly as today.
* A separate CI workflow (`nzl-jkbms-bl602-bridge.yaml`) builds *this* branch to a
  *separate* release tag (`jkbms-bl602-bridge`) so we get a testable binary without
  touching production.

---

## The key simplification: feed the SAME globals

The wired driver (`src/driver/drv_jkbms.c`) decodes the Modbus register block into a
set of globals — `g_packV`, `g_packA`, `g_soc`, `g_cellMv[]`, `g_remainAh`,
`g_designAh`, `g_cycles`, temps, MOS flags, `g_valid`. **Everything downstream**
(`/nzl/status`, `/nzl/data`, `/nzl/id`, the index page, and the BLE clone frame
builder `JK_BuildBleCellInfoFrame`) reads only those globals.

So the bridge does **not** invent a new data path. It swaps the *source* that fills
those globals from "Modbus poll" to "frames arriving over BLE-central", and the
whole WiFi/app contract is reused unchanged.

### Data path for the app (two options; we implement the robust one)

The app's authoritative decode happens on the raw JK frame. To avoid guessing JK02
offset maps blind, bridge mode **relays the real BMS frames verbatim**:

* `/nzl/frame`  → the real BMS 0x96 cell-info frame, verbatim hex (not rebuilt).
* `/nzl/devinfo`→ **new** endpoint: the real BMS 0x97 device-info frame, verbatim hex.
  The app fetches this once (as it does over direct BLE) to pick the right
  decoder variant (JK02_24S vs JK02_32S), then decodes `/nzl/frame` with its
  existing `jk_frame_decoder.dart`. This mirrors the native BLE flow exactly.

For liveness/monitor only (`/nzl/status`, `/nzl/data`, `/nzl/id` `bms:true`) the
dongle also does a **minimal scalar decode** (pack V, current, SOC, remain Ah) from
the raw frame to fill the globals. These are non-authoritative; the app's real
decoder on `/nzl/frame` is the source of truth. Exact scalar offsets get pinned
from a real on-bench frame capture (see "Bench gates").

---

## Components

### 1. `platforms/BL602/obk_ble_central.c` (new)
The BLE-central state machine. Zephyr host API (same vintage as `obk_ble.c`):

1. `bt_le_scan_start(BT_LE_SCAN_ACTIVE, cb)` — scan for the target.
2. Match the target by BLE MAC (the adopted pack) or, first-time, by name/FFE0 adv.
3. `bt_conn_create_le(addr, BT_LE_CONN_PARAM(...))` — connect as central with
   **weak-peer-tuned params** (see below).
4. On connect: `bt_gatt_discover` FFE0 → FFE1 (value_handle) → CCC (ccc_handle).
5. `bt_gatt_subscribe(FFE1 ccc)` — receive notifications.
6. Write `0x97` once (device info), then poll `0x96` on a timer.
7. Reassemble notification chunks into complete 300-byte frames (SOF `55 AA EB 90`),
   hand each to `JK_OnBleFrame(buf,len)` in the driver.
8. On disconnect: mark `g_valid=false`, back off, re-scan. A reconnect is normal
   housekeeping, **never** surfaced to the app as an error — WiFi keeps serving the
   last snapshot and `/nzl/status` reports link age.

**Connection parameters (anti-dropout, the whole point):**
* Supervision timeout ~4–6 s (survives a burst of missed events during WiFi TX).
* Slave latency allowance.
* Relaxed connection interval (~30–50 ms), not the aggressive default.
* WiFi power-save stays off; no MQTT; keep the radio calm.

### 2. `src/driver/drv_jkbms.c` (edits, all under `#if NZL_BLE_BRIDGE`)
* `JK_OnBleFrame(const uint8_t *f, int n)` — classify by `f[4]` type byte:
  * `0x02` (cell info): store raw into `g_bleCell[300]`, set `g_bleCellLen`,
    minimal-scalar-decode into globals, set `g_valid`, stamp `g_lastFrameMs`.
  * `0x03` (device info): store raw into `g_bleDev[]`, parse model → 24S/32S
    `g_jkDataOffset`, set the user battery name if present.
* Bridge-mode gating: `JK_RunQuickTick()` skips `JK_PollSend/JK_PollRead` (UART not
  wired to a BMS in this mode); the central module drives data instead. The ES0
  button handling stays.
* `JK_HttpFrame`: in bridge mode serve `g_bleCell` verbatim; else current behaviour.
* `JK_HttpDevInfo` (new, `/nzl/devinfo`): serve `g_bleDev` verbatim.
* A `g_valid` staleness guard: clear it if no frame for > ~5 s so a dropped link
  shows as "no data", never stale-forever.

### 3. `platforms/BL602/pre_build.sh` (edit)
When `NZL_BLE_BRIDGE=1` is in the build env:
* install `obk_ble_central.c` into the sharedApp dir (like `obk_ble.c`),
* append `CONFIG_BT_CENTRAL:=1` and `CONFIG_BT_OBSERVER:=1` to the role sed,
* define `-DNZL_BLE_BRIDGE=1`.
Default (flag unset): no-op — shipping build unchanged.

### 4. `.github/workflows/nzl-jkbms-bl602-bridge.yaml` (new)
Builds this branch with `NZL_BLE_BRIDGE=1` → release `jkbms-bl602-bridge`
(separate from production). Gives us a flashable binary to bench-test.

---

## Multi-connection note (not needed for Mode A, confirmed anyway)

The host sizes its connection pool as `struct bt_conn conns[CONFIG_BT_MAX_CONN]`
with `CONFIG_BT_MAX_CONN = CFG_CON = CONFIG_BT_CONN` (make var). Mode A holds **one**
link, so `CONFIG_BT_CONN:=1` (today's value) is enough — no change. Mode B (two
links) would set it to `2`; the controller is the full `blecontroller_602_std`
variant, but its baked max-link count is not provable from source — a 2-link test
build is the gate before relying on Mode B.

---

## App contract deltas (for the app team)

The whole adoption flow is **over WiFi** (HTTP), not BLE. BLE is used only for the
one-time WiFi provisioning (existing A100/A103); after that the app talks to the
dongle over WiFi for everything, leaving the dongle's BLE free for the pack link.

Flow:
1. App → dongle over BLE: set WiFi (existing A100/A103). One time.
2. Dongle joins WiFi; app switches to WiFi (`/nzl/*`).
3. App → `GET /nzl/bmsscan` → returns `{"scanning":N,"bms":[{"mac","name","rssi"}]}`.
   Poll until `scanning:0`; the `bms` array is the pick-list. (Dongle scans BLE as
   an observer — not a connection — so this coexists with WiFi.)
4. App → `GET /nzl/bmsadopt?mac=AA:BB:CC:DD:EE:FF` → `{"ok":true}`. Dongle persists
   the MAC and opens its BLE-central link to that pack.
5. App reads data over WiFi: `GET /nzl/devinfo` once (verbatim 0x97 → pick the JK
   decoder variant 24S/32S), then `GET /nzl/frame` (verbatim 0x96) as it already
   decodes today. `GET /nzl/id` now also reports `bridge/pack/linked`.
6. `GET /nzl/bmsforget` drops the pack; a 6 s **ES0 button hold** clears WiFi **and**
   the adopted pack (but NOT the per-device code) → dongle back to clean setup.

Data decode path: **no change** to the JK decoder — the app already decodes real JK
frames; it just fetches them over WiFi instead of BLE. MACs are MSB-first strings.
No new BLE characteristics needed.

### Power-loss fallback + hand-off contract (for the app team)

The dongle is powered from the pack it monitors, so if the pack hits UVP and the
dongle loses power it goes dead until the pack charges back up. The firmware
recovers itself on power-restore (WiFi creds + adopted pack MAC are persisted in
easyflash → it auto-rejoins WiFi and auto-reconnects to the pack, no user action).

While the dongle is dead it is **not** holding the BMS's one BLE connection slot, so
the app can fall back to the **direct-BLE** path to the BMS (the app's original
pre-dongle behaviour — same FFE0/FFE1, auth and decoder), range permitting (direct
BLE talks to the JK's weak internal radio, so you must be near the pack).

The BMS accepts **one** BLE connection at a time, so the app and the dongle can never
both hold it. The app rule:

> Prefer the dongle over WiFi whenever it is reachable (`GET /nzl/id` responds). Only
> when the dongle is unreachable, fall back to connecting the BMS directly over BLE.
> **When the dongle reappears** (`/nzl/id` responds again), **drop the direct-BLE link
> to the BMS** so the dongle can reclaim the single slot, then resume reading over WiFi.

If the app keeps the direct-BLE link up after the dongle revives, the dongle's central
reconnect will keep failing (it backs off and retries forever — no deadlock, but no
data through the dongle until the app releases the link). Full cycle, all automatic
once the app follows the rule: dongle up → WiFi; pack dies → dongle dead → app
direct-BLE; pack recovers → dongle back → app releases BLE → dongle re-takes it → WiFi.

Power-sourcing note (hardware, not app): powering the dongle from an always-on rail
(pre-discharge-MOS, same domain that keeps the BMS MCU alive through UVP) lets it ride
through the cut and report the undervoltage/cutoff live, instead of going dark. On the
switched load side it dies and auto-recovers, leaving a blind spot during the outage.

---

## Bench gates (must pass before this is trusted on a customer unit)

1. **Build**: branch CI produces `jkbms-bl602-bridge` whole-image + OTA. (Flash via
   the production tool pointed at the bridge image, or OTA onto a bench unit.)
2. **Central connects** to a real JK BMS: scan → connect → discover FFE0/FFE1 →
   subscribe → first 0x96 frame received and reassembled (watch the serial log).
3. **Offsets pinned**: capture one real 0x96 + 0x97; confirm the minimal scalar
   decode (V/A/SOC/remain) matches the app's decode of the same `/nzl/frame`.
4. **App end-to-end**: app on WiFi shows live, correct data via `/nzl/devinfo` +
   `/nzl/frame`.
5. **Stability soak**: ≥24 h holding the BLE link with WiFi active; count
   disconnects and reconnect recovery time. Tune conn params until drops are rare
   and recovery is sub-5 s and invisible to the app.

## Known risks / open questions

* **JK BLE auth**: first-connect 0x96/0x97 use all-zero auth (works). Whether a
  *held* connection's periodic 0x96 needs rotating auth is a known-unknown
  (`jkbms-protocol` skill). If it does, we must replicate the app's auth generator.
  Mitigation path: hold one long connection and re-poll; if the BMS stops answering
  after N polls, that confirms rotating auth is required.
* **32S offset map** for the minimal scalar decode — pin from a real capture.
* **Which pack models** customers have (24S vs 32S) — affects the devinfo-driven
  variant selection; the verbatim relay makes this the app's problem, as it already
  is over BLE.
