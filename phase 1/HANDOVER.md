# Handover – ECNG 4504 maze robot, phase 1 (27 Nov 2026)

Team: Malak Mekky, Malak Taha, Jannah Hella
Firmware in this zip: x may still have v1.22 until it is flashed)
GitHub: github.com/malakmekky/4504_EmbeddedProject (phase 0 files in `phase 0/`, this code in `phase 1/`)

## What the project does

ESP32 DevKit (classic ESP32, "WiFi_BT N4xx", no GPIO16/17) line-following robot.
- **TRAIN**: leaves the start circle, explores the whole maze and builds a map (graph: every
  junction is a node with x/y in ms of driving, exits N/E/S/W, neighbours + lengths). Finds the
  end circle. When everything is explored it runs Dijkstra start → end and saves the shortest
  path in flash.
- **SOLVE**: drives the saved shortest path.
- A Python app on the Mac sends the commands over BLE and shows / logs everything. All
  decisions are made on the ESP32.

## Set up on a new Mac

1. **ESP-IDF v5.4** (terminal, no VS Code extension needed):
   ```bash
   mkdir -p ~/esp && cd ~/esp
   git clone -b v5.4 --recursive https://github.com/espressif/esp-idf.git v5.4/esp-idf
   cd v5.4/esp-idf && ./install.sh esp32
   ```
2. **Python app**:
   ```bash
   cd "phase 1/pc_app"
   python3 -m venv .venv
   .venv/bin/pip install --upgrade pip
   .venv/bin/pip install -r requirements.txt
   ```
3. macOS: allow Bluetooth for Terminal (System Settings → Privacy & Security → Bluetooth).
   If the ESP32 doesn't show up as `/dev/cu.usbserial-*`, the cable may be charge-only.

## Flash the car

ESP32 on USB, **12 V off**, in a terminal in the `phase 1` folder:
```bash
. ~/esp/v5.4/esp-idf/export.sh
idf.py -p /dev/cu.usbserial-0001 flash
```
(`ls /dev/cu.*` shows the port name.) It worked if every part says `Hash of data verified.`
and it ends with `Hard resetting`. `idf.py flash` rebuilds first. The `build/` folder is not
in the zip, the first build takes a few minutes.

## Run it

Unplug USB, power from 12 V, car in the start circle facing along the line. In the macOS
Terminal app:
```bash
cd "phase 1/pc_app"
.venv/bin/python maze_controller_live.py     # same as maze_controller.py + live map window
```
Commands: `forget` (erase saved map/path, do this before training a new maze), `train`,
`solve`, `stop`, `path`, `status`, `quit`.
Logs: `pc_app/logs/run_*.log`, map pictures `pc_app/logs/map_*.png` / `livemap_*.png`.

## Wiring

| Part | Pin | ESP32 |
|---|---|---|
| L298N | ENA / IN1 / IN2 (left) | GPIO 21 / 19 / 18 |
| L298N | IN3 / IN4 / ENB (right) | GPIO 22 / 23 / 4 |
| L298N | 12 V in | supply / battery + |
| L298N | 5 V out | ESP32 5V/VIN (disconnect while USB is plugged in) |
| HW-871 sensors | OUT1 (leftmost) … OUT5 (rightmost) | GPIO 25, 33, 32, 35, 34 |
| HW-871 | VCC | ESP32 **3V3** (34/35 are input only, not 5 V tolerant) |
| all | GND | common ground |
Remove the ENA/ENB jumpers on the L298N.

## Files

| Path | What |
|---|---|
| `main/main.c` | startup: NVS, BLE, robot task (core 1) |
| `main/robot.c` | state machine: IDLE, LEAVE_START, FOLLOW, NODE, TURN, UTURN, EXIT_CIRCLE, RECOVER, FINISHED |
| `main/maze.c` | the map, exploration (DFS: unexplored exit R>S>L>B, else drive to nearest unexplored), Dijkstra, flash storage, solve-step logic |
| `main/config.h` | **all pins and tuning values** |
| `main/ble_link.c` | NimBLE GATT server (service 7a1e0001-…, CMD 7a1e0002 write, STATUS 7a1e0003 notify) |
| `main/motors.c`, `sensors.c` | L298N (LEDC 8 bit, 1 kHz), 5 IR sensors (bit 0 = leftmost, 1 = black) |
| `pc_app/maze_controller.py` | the BLE app |
| `pc_app/maze_controller_live.py` | temporary version with a live map window |
| `test/maze_sim/` | runs `maze.c` on the PC against simulated mazes, incl. the lab track: `./run2.sh 200 0.15 0.05 0.05 0.03` (runs, distance noise, missed junction, missed branch, fake branch) |
| `embeddedPhase1_versionHistories.rtf` | version history (v1.0–v1.15 written there, newer below) |
| `reference/` | project charter + phase 0 Arduino code |

## Versions after v1.15 (add these to the .rtf)

- **v1.16** comments rewritten, no code change.
- **v1.17** map fixes for dense tracks: match tolerance capped at 0.6 × the shortest line
  measured (`MATCH_TOL_EDGE_FRAC`, MIN 200, MAX 600); a known node only matches if its known
  lines are seen again; dead ends always new; a junction driven over without seeing it is fixed
  later (`SPLIT` / `MISSED` messages); `FIX` when a turn ends on a different line; solve run
  checks distances (too-early junction = fake, planned S driven past = skipped); distances saved
  in flash.
- **v1.18 / v1.19** drift check (SKIP drift) only when the center sensor was white;
  KP 25 → 35; turn check only for clear 180s.
- **v1.20** last semester's (team 5) line following / alignment / junction check. **Removed
  again**, the team preferred v1.19.
- **v1.21** end circle: 150 ms of all black while driving = circle (`CIRCLE_DRIVE_TIME`), even
  when node checks are paused; confirm creep needs 70% of readings with ≥4 sensors black.
- **v1.22** a turn that misses its line goes back to it (keeps turning if it was slow, turns
  back slowly if it spun past) instead of a full 360 search that put the car on the wrong line.

- **v1.23** a node check dropped as drift now counts the creep time as driving distance
  (before, every SKIP drift lost ~180 ms from the edge length).
- **v1.24** maze.c: a junction missed on a known line. If we drove much further than the known
  edge and the next node on the same line fits the distance better, we are at that node
  (`MISSED node N on the way (known line)`). Simulator: 5% missed junctions 1169 -> 1279 / 1500,
  all mistakes together 706 -> 878 / 1500, exact sensors still 1500 / 1500.
- **v1.25** if the bar is still on the junction square after the creep, keep creeping up to
  `JUNCTION_EXTRA_CREEP_MAX` (100 ms, 0 = off), so "straight" is read past the junction.
- **v1.26** calmer trial values in config.h: NORMAL_SPEED 110 -> 95, FOLLOW_MAX_SPEED 150 -> 115,
  KP 35 -> 18 (phase 0 values that worked). v1.23 to v1.26 are built but **not tested on the car**.
- **v1.27** forward kick (KICK_SPEED, START_KICK_TIME 150 ms) when TRAIN/SOLVE starts, because the car did not
  leave the start circle at speed 95. robot.c, config.h.
- **v1.28** (a) after every branch is explored the car now drives back to the end circle and prints
  `MAZE EXPLORED` (maze.c step 3, maze.h `maze_explored()`, robot.c stFinished); (b) FOLLOW gives a short kick
  (KICK_SPEED, KICK_TIME) when it starts from standing still. Simulator still finds the shortest path (298/300 at
  10% noise) and the car ends at the end circle in every run. Not tested on the car.
- **v1.29** speeds raised because the motors were too weak: NORMAL 95->130, FOLLOW_MAX 115->170, SCAN 90->120,
  TURN 120->150, SEARCH 100->130, KP 18->24 (config.h). Not tested on the car.
- **v1.30** the ENA/ENB wires were swapped on the car (fixed on the car). Speeds back to NORMAL 95, FOLLOW_MAX 115,
  SCAN 90, TURN 120, SEARCH 100, KP 18; pins unchanged. Not tested on the car.

## Where it stands / known problems

- Tested on the lab track (photo: start circle bottom right, end circle top left, two crosses on
  the middle vertical line, boxes at the top). In the simulator the map code finds the shortest
  path every time with exact sensors, ~83% with 15% distance error, ~40% when junctions are
  also missed sometimes. **On the real car the map is still often wrong.**
- Main causes seen in the logs:
  1. **Power**: `BOOT last restart: power-on / BROWNOUT` during runs = the ESP32 lost power.
     Lab supply must be 12 V with the current limit at **~3 A** (it was 0.8 A). Check the 5 V
     and GND wires to the ESP32.
  2. **Drifting off the line** (`LOST drifted off`) on almost every stretch, which makes the
     driving-time distances wrong and makes it miss branches.
  3. **SKIP drift right after leaving the start** (sensors `11000 then 10000`): start the car
     pointing straight along the line.
  4. Turns that fail (`WARN turn failed`), v1.22 should handle most of them, not tested yet.
- v1.21 and v1.22 are **built but not tested on the car yet**.
- How to read a run: the first node should be corner A at ~0.8–1 s, `exits=ES -> R`. If the
  first node is already wrong, everything after it is too.
- Useful log messages: `NODE id (x,y) exits=… new/known/loop/END -> move why`,
  `SKIP drift (sensors …)`, `SPLIT`, `MISSED`, `FIX`, `TURN missed the line …`,
  `WARN turn failed`, `LOST drifted off / full spin`, `BOOT last restart: …`.

## Rules the team agreed on

- Small changes only, and add a version entry for every change.
- Don't push to GitHub without asking.


v1.36 (2026-11-28): TEST_MODE 3 speed ramp added in robot.c; config.h currently TEST_MODE 3 (set back to 0 after the test); maze_controller.py connect timeout fix. Code otherwise = v1.32.

v1.37 (2026-11-28): speeds/KP back to GitHub 26 Nov values, TEST_MODE 0, TRAIN_LEFT_FIRST switch added. See VERSION_NOTES.
