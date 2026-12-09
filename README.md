# 2026 FRC REBUILT Hub node: Talos Field Control Protocol v1.7

This branch (`talos-v1.7`) replaces the 4201 UDP node with the team's v1.7 protocol. The Hub is an **HTTP client of the Arena**
and an **HTTP server for the engineering tool**, over the same W5500 wired Ethernet as before. The UDP firmware is in the
git history (`main`).

| What | Value |
| --- | --- |
| Blue Hub / Red Hub | `172.30.10.202` / `172.30.10.203` (static, the shop LAN) |
| Arena | `172.30.10.1:8094` (`talos-cheesy-bridge` on the gateway) |
| Sync | `POST /api/v1.7/hubs/{red-hub\|blue-hub}/sync` every 100 ms, header `X-Talos-Key` |
| Engineering | Hub port `8085`: `GET /debug/status`, `PUT`/`DELETE /debug/override`, `POST /debug/stop`, header `X-Engineering-Key` |

The protocol text says the Arena is on port 8084. On the gateway that port belongs to Talos-EnergyLab, so `ARENA_PORT`
defaults to 8094 (change it with `-D ARENA_PORT=...`).

## Code layout

* `src/hub_logic.h` is everything the protocol decides, with no Arduino or network code: the phase state machine (a Hub that
  did not take part in PRESTART never joins a running match; AUTO is settled and frozen before TRANSITION_SHIFT is reported;
  POST_MATCH is reported only after the last ball is in; a 500 ms silence is TIMEOUT and is never resumed), the scoring
  windows, the lights, and the **motor preset table** (`motorPreset`, the one place to calibrate).
* `test/host_test.cpp` tests that on a laptop: `g++ -std=c++17 -I src test/host_test.cpp -o host_test && ./host_test`.
* `src/main.cpp` is the hardware around it: a 1 kHz photogate task that records each ball's first-blocked time (confirmed after
  15 ms, so a held beam scores once), the sync client, the engineering server, and the Uno link.

## Hardware, unchanged

W5500 on SPI (CS 14, MISO 12, MOSI 11, SCK 13). Photogates on GPIO 33, 34, 35, 36 (low = blocked). GPIO 15 -> Uno D2, 9600 baud,
6-byte frames. The Uno firmware in `uno/` is **not** changed and does not need re-flashing.

The Uno has one motor output and ten fixed light patterns; the protocol has two motors and free colours. So: the motor follows
`rollers` (set `-D UNO_MOTOR_FROM_FEEDER=1` for the feeder), `feeder` is reported in the status only, PULSE is shown as the Uno's
flash, and brightness cannot be changed. There is no hardware e-stop input on this board; the Uno stops itself after 300 ms of
silence from the ESP32.

## Build and flash

The two keys are read from the environment and are never in the repo:

```powershell
$env:TALOS_HUB_KEY = "<the key in /etc/talos-shop/cheesy-bridge.env on the gateway>"
$env:TALOS_ENGINEERING_KEY = "<any long random string; keep it for the engineering tool>"
py -m platformio run -e blue-hub -e red-hub
py -m platformio run -e blue-hub -t upload --upload-port COMy      # the blue Hub's ESP32 only
py -m platformio run -e red-hub  -t upload --upload-port COMy      # the red Hub's ESP32 only
```

**Stop the motor path (unplug its power) before flashing.** Do not flash `blue-hub` onto the red ESP32 or the reverse: the build
selects the alliance, the MAC and the IP. The `-bench` environments let engineering overrides run the motors outside a match,
for bench work only.

The serial log (115200 baud) shows the address, every phase change and the totals; it never prints a key.

## Motor presets

The protocol leaves the numbers to the engineering team. `motorPreset()` in `hub_logic.h` ships with `1.00 / 1.00` (full speed, as the old firmware ran) in
every running phase and `0 / 0` everywhere else (IDLE, PRESTART, POST_MATCH, STAFF_SAFE, ALL_SAFE, ABORTED, TIMEOUT). The numbers are
uncalibrated defaults. Test a new build with the motors unpowered first. `-D MOTOR_SCALE=0.5` scales every output down while
calibrating.

## Not covered by the protocol text, so decided here

* The photogate confirmation time is 15 ms and the gap between two balls on one gate is 50 ms.
* Time sync assumes the Arena read its clock half a round trip before the reply arrived, and time on the Hub only moves forward.
* Motor overrides outside a match are refused unless built with `BENCH_MOTOR_TEST=1` (the protocol's "field enable permit"
  has no hardware signal here).
* This protocol has not yet been run against real hardware by anyone; the Arena side is tested, the Hub logic is tested on a
  laptop, and this firmware has not yet been flashed.
