# Handover – ECNG 4504 line-maze robot, phase 1 – v1.41 (28 Nov 2026)

Team 4: Malak Mekky, Malak Taha, Jannah Hella. AUC, Fall 2026.
GitHub: github.com/malakmekky/4504_EmbeddedProject (phase 0 in `phase 0/`, this code in `phase 1/`)
This file is the newest handover. `HANDOVER.md` and `HANDOVER_FULL.md` are older (v1.22 / v1.37).

## What is in the code now

v1.41 = the team's v1.39 zip ("zvey drive") + two changes made after it:

| Part | Where it comes from |
|---|---|
| Line following | zvey car: PD on a -4..4 error table, a wheel reverses when the correction is bigger than the base speed (`ZV_KP 20`, `ZV_KD 35`, `ZV_BASE_SPEED 90`) |
| Turns | zvey tank turns: one wheel forward, the other backward at `ZV_TURN_SPEED 160`, 250 ms blind spin, then until the center sensor is on the line (gives up after 4 s) |
| Dead end / lost line | zvey: sweep 450 ms toward the last error then tank U-turn. Line lost with error ≥ 3 = drift: sweep 1.5 s, then stop with ERR |
| Circles | zvey: back out 450 ms, tank U-turn |
| **Junction + end detection** | **our old v1.37 logic (v1.41)** – see below |
| Map / exploration / shortest path | ours (`maze.c`): explores every branch incl. loops, right > straight > left > back, Dijkstra start → end, saved in flash |
| Python app | live map window works on Mac and Windows (v1.39) |

Junction + end detection (v1.41, `junction()` and `stFollow()` in `robot.c`):
- a junction is only checked when a side pair is black (`11000` / `00011`), after the car has seen a
  centered line since the last junction, and not within 300 ms of a turn
- read again 15 ms later to confirm, creep at `SCAN_SPEED` for `NODE_TIME` 130 + `PIVOT_CREEP_TIME` 50 ms
  collecting left / right, keep creeping up to 100 ms more while still on the junction square
- straight = black in the middle sensors after the creep
- end circle = still all black after the creep and 70 % of the readings over the next 120 ms have 4+ black,
  or all black for `CIRCLE_DRIVE_TIME` 150 ms while following
- the old "SKIP drift" check is **not** back (it threw away real corners)

## Versions after v1.39 (add to the .rtf, `VERSION_NOTES_v1.23-v1.39.txt` has the older ones)

- **v1.40** – the zvey "end bubble" (4+ black after 300 ms) called the 4-way crossing the END because our
  car is slower than zvey's; added a 250 ms confirm. Replaced by v1.41.
- **v1.41** – junction and end-circle detection back to our v1.37 logic (above). Zvey line following,
  tank turns, dead ends and backing out of circles unchanged. v1.40's `ZV_BUBBLE_CONFIRM` removed.
  Built on the Mac, **not tested on the car yet**.

## Set up on a new Mac

```bash
mkdir -p ~/esp && cd ~/esp
git clone -b v5.4 --recursive https://github.com/espressif/esp-idf.git v5.4/esp-idf
cd v5.4/esp-idf && ./install.sh esp32
```
Python app:
```bash
cd "phase 1/pc_app"
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
```
macOS: System Settings → Privacy & Security → Bluetooth → allow Terminal. Don't pair the car in the
Bluetooth settings, the app finds "LineBot" by itself.
(Windows: ESP-IDF in `C:\esp\v5.4.5\esp-idf`, port `COM7`, `.venv\Scripts\python`.)

## Flash

ESP32 on USB, 12 V off, L298N 5 V wire unplugged from the ESP32, in the `phase 1` folder:
```bash
. ~/esp/v5.4/esp-idf/export.sh
idf.py -p /dev/cu.usbserial-0001 flash monitor
```
`flash` builds first. Good flash = `Hash of data verified.` for every part and `Hard resetting`.
Exit the monitor with `Ctrl+]` before starting the app. `ls /dev/cu.*` shows the port.
Notes: building rewrites `sdkconfig` (the one in the repo is the Windows / IDF 5.4.5 copy, both work).
`.vscode/settings.json` points to `C:\esp` / `COM7`, so on a Mac use the terminal, not the VS Code buttons.

## Run

Unplug USB, 12 V with the current limit at ~3 A, car in the start circle facing along the line.
```bash
cd "phase 1/pc_app"
.venv/bin/python maze_controller_live.py     # or maze_controller.py without the map window
```
Commands: `forget` (always before training a new maze), `train`, `solve`, `stop`, `path`, `status`, `quit`.
Quit with `quit` so the log is saved: `pc_app/logs/run_*.log`, `map_*.png`, `livemap_*.png`.
Training is done when it prints `MAZE EXPLORED`.

Test modes (`TEST_MODE` in `config.h`, flash again after changing): 1 sensors, 2 each wheel,
3 speed ramp (PWM 70 → 220), 4 tank turn right/left. Set it back to 0 for normal runs.

## Wiring

| Part | Pin | ESP32 |
|---|---|---|
| L298N left | ENA / IN1 / IN2 | GPIO 21 / 19 / 18 |
| L298N right | IN3 / IN4 / ENB | GPIO 22 / 23 / 4 |
| HW-871 | OUT1 (leftmost) … OUT5 (rightmost) | GPIO 25, 33, 32, 35, 34 |
| HW-871 | VCC | ESP32 3V3 |
| L298N | 12 V in / 5 V out | supply + / ESP32 5V (unplug while USB is in) |
| all | GND | common ground |
ENA/ENB jumpers removed. Sensor bit 0 = leftmost, 1 = black; logs print bit 0 first, so `11000` =
line under the left sensors.

## Files

| Path | What |
|---|---|
| `main/robot.c` | driving: zvey follow / turns + our junction detection (v1.41) |
| `main/maze.c`, `maze.h` | map, exploration, Dijkstra, flash storage, solve steps |
| `main/config.h` | all pins and tuning values (`ZV_*` = zvey driving) |
| `main/motors.c`, `sensors.c`, `ble_link.c`, `main.c` | L298N PWM, IR sensors, BLE (service 7a1e0001-…), startup |
| `legacy/robot_v1.37.c` | the old full robot.c (PID, alignOnLine, RECOVER) |
| `pc_app/` | BLE apps, logs |
| `embeddedPhase1_versionHistories.rtf`, `VERSION_NOTES_*.txt` | version history |

## Where it stands / known problems

- Last car run (v1.39 zip, 02:43): turned at the first corner, then called the 4-way crossing the END
  and stopped training after 3 nodes. v1.41 should fix that, not tested yet.
- Earlier runs (v1.37 code): corners thrown away as "drift" turned the map 90° and the start circle got
  called the END. The drift check is not in v1.41.
- **Power**: `BOOT last restart: power-on / BROWNOUT` in the middle of a run = the ESP32 lost power.
  Use ~3 A current limit, short thick wires; test with the ESP32 on USB power.
- The car is slow at low PWM (L298N loses ~2 V). Use TEST_MODE 3 to find a good `ZV_BASE_SPEED`.
- What to send when something goes wrong: the `run_*.log` + map PNG + a video.

## Team rules

- Small changes only, a version entry for every change (.rtf).
- Don't push to GitHub without asking the team.
