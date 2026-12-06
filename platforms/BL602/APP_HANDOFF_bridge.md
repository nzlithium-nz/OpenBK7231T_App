# NZ Lithium app — BLE-bridge dongle support (app-dev handoff)

## What's new
The dongle can now act as a **bridge** for a JK BMS we can't wire into: it connects
to the BMS over **BLE** (the dongle is the BLE client) and serves that pack's data to
the app over **WiFi**. The app talks to the dongle entirely over WiFi/HTTP for both
setup and data. **BLE is used only once, for WiFi provisioning** — after that the app
never needs a BLE connection to the dongle.

**The JK data decoder does not change.** The dongle serves the pack's real JK frames
verbatim; the app decodes them with the code it already has. The only new work is the
pack-adoption flow and a power-loss fallback rule.

---

## Flow

1. **Provision WiFi** over BLE — unchanged (existing A100/A103 flow). One time.
2. Dongle joins WiFi. From here the app uses WiFi/HTTP only.
3. **Scan for packs:** `GET /nzl/bmsscan`, poll until `scanning` is 0, show the list.
4. **Adopt:** user picks a pack → `GET /nzl/bmsadopt?mac=…`. Dongle links to it.
5. **Read data:** `GET /nzl/devinfo` once (to pick 24S/32S decoder), then `GET /nzl/frame`
   on your normal refresh. `GET /nzl/id` tells you link state.

---

## HTTP endpoints (all GET, on the dongle's IP)

### `GET /nzl/bmsscan`  → JSON
Triggers/continues a BLE scan for nearby JK packs. **Poll it** (~1 s) until
`scanning` is 0; the `bms` array is then the final pick-list. Calling it again after
it finishes starts a fresh scan (a refresh).
```json
{ "scanning": 1, "bms": [] }
```
then, when done:
```json
{ "scanning": 0, "bms": [
  { "mac": "C8:47:8C:12:34:56", "name": "JK-B2A8S20P", "rssi": -58 },
  { "mac": "C8:47:8C:AA:BB:CC", "name": "JK BMS",      "rssi": -71 }
] }
```
- `mac` — MSB-first string, what you pass back to adopt.
- `name` — the pack's advertised BLE name (falls back to "JK BMS" if none).
- `rssi` — signal; sort/show strongest first. Up to 8 packs returned.

### `GET /nzl/bmsadopt?mac=C8:47:8C:12:34:56`  → JSON
Links the dongle to that pack (persists it; survives reboot).
```json
{ "ok": true }
```
```json
{ "ok": false, "err": "bad mac" }   // malformed/missing mac
```
After `ok:true`, poll `/nzl/id` for `linked:true`, then start reading frames.

### `GET /nzl/bmsforget`  → `{ "ok": true }`
Drops the adopted pack; dongle goes back to idle/setup.

### `GET /nzl/devinfo`  → text/plain
The pack's real **0x97 device-info** frame as hex (same bytes you'd get over direct
BLE). Fetch **once** after adopting to select the decoder variant (24S vs 32S), the
same way you already do over BLE (0x97 then 0x96). Empty body until it has arrived.

### `GET /nzl/frame`  → text/plain
The pack's real **0x96 cell-info** frame as hex — decode with your existing JK parser.
Empty body when there's no live data (dongle not linked / pack asleep). This is your
live-data poll.

### `GET /nzl/id`  → JSON  (existing endpoint, extended)
```json
{ "name":"NzLfp 12/345", "serial":"C8E713B0B485", "fw":"1.0",
  "mode":"sta", "sta_ip":"192.168.1.42", "ap_ip":"192.168.4.1",
  "rssi":-45, "bms":true, "mac":"C8E713B0B485",
  "bridge":true, "pack":"C8:47:8C:12:34:56", "linked":true }
```
New fields when the firmware is a bridge build:
- `bridge:true` — this dongle is a BLE-bridge build.
- `pack` — the adopted BMS MAC (empty string if none adopted).
- `linked` — `true` when the BLE link to the pack is up and data is flowing.
Use `bms` / `linked` as the "do I have live data" flag.

---

## Power-loss fallback + BLE hand-off (important)

The dongle is powered from the pack. If the pack hits undervoltage cutoff the dongle
loses power and goes dead until the pack charges back up (it then **auto-recovers** —
WiFi and the adopted pack are remembered, no re-setup).

While the dongle is dead it is **not** holding the BMS's BLE connection, so the app can
fall back to connecting the BMS **directly over BLE** (your original pre-dongle path —
same FFE0/FFE1 + decoder), as long as the phone is near the pack.

The BMS allows **one** BLE connection at a time, so the app and the dongle can never
both hold it. **Rule:**

> Prefer the dongle over WiFi whenever `GET /nzl/id` responds. Only when the dongle is
> unreachable, connect the BMS directly over BLE. **When the dongle comes back**
> (`/nzl/id` responds again), **drop your direct-BLE link to the BMS** and resume
> reading over WiFi — otherwise the dongle can't reclaim the pack and you'll get no
> data through it.

Full cycle, all automatic once you follow that rule: dongle up → WiFi; pack dies →
dongle dead → app direct-BLE; pack recovers → dongle back → app releases BLE → WiFi.

---

## Notes
- MAC strings are MSB-first (`AA:BB:CC:DD:EE:FF`), same format throughout.
- The dongle auto-reconnects to the adopted pack on every boot — no re-adoption needed
  after a power cycle. A 6 s hold of the ES0 button is a factory reset (clears WiFi +
  adopted pack, keeps the device's own code).
- This is a test build on the `ble-central-bridge` branch / `jkbms-bl602-bridge`
  release — not production firmware yet. Endpoint shapes are stable; behaviour is
  being bench-verified.
