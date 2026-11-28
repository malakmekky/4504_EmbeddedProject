# FULL HANDOVER - ECNG 4504 line-following maze robot, Phase 1
Written 2026-11-28 (Cairo time, ~01:35), for continuing on a Mac.
Team 4: Malak Mekky, Malak Taha, Jannah Hela. Course ECNG 4504, AUC, Fall 2026.
GitHub: https://github.com/malakmekky/4504_EmbeddedProject (last push 2026-11-26 21:25, "thursday 26 nov")
Reference car (team 5, Arduino Mega): https://github.com/elshazlio/ecng4504-maze-solver_team_5

Two zips go with this file:
- `embeddedProject_v1.36_full.zip` = v1.32 code + speed-ramp test mode; config.h is TEST_MODE 3 (ramp test), speeds 90/80/120.
- `embeddedProject_v1.37_full.zip` = **the one to use**: v1.32 code + ramp test mode available + speeds and KP of the GitHub 26 Nov version (NORMAL 110, SCAN 90, FOLLOW_MAX 150, SEARCH 100, KP 35) + TEST_MODE 0 + TRAIN_LEFT_FIRST switch.
Neither zip contains `.venv` or `build/` (create them on the Mac, section 3).
**v1.36 HAS been run on the car (user report, 2026-11-28 01:37): the car works / runs, but it does not train properly.** No log or details of the failure were given yet. v1.37 (speeds/KP of the GitHub version, TRAIN_LEFT_FIRST) has NOT been run on the car. Other v1.27+ changes were only checked in the simulator and by syntax checks apart from what the v1.36 run showed.

---------------------------------------------------------------------------------------------------
## 0. The 60-second summary

- Goal for the demo (2026-11-28): car sits in the start circle, `train` -> it explores EVERY branch of a maze with loops and
  many dead ends, drives to the end circle, prints `MAZE EXPLORED` in the terminal. Then `solve` -> drives the shortest path
  start -> end.
- Software state: v1.36 runs on the car but **training does not work properly yet** (user report; send the run log + map PNG to diagnose). v1.37 not run on the car yet.
- Hardware state (the real problem): **the ESP32 resets when the motors load the supply**, and the **car is slow** (L298N loses ~2 V,
  PWM 70-90 is only ~30-35 % duty). Fix power first, then tune speed. Logs from 00:55 and 01:00 show `BOOT last restart: power-on, up 2 s / up 11 s`
  right after driving starts = power loss, not a code bug.
- Next action: flash v1.37 with `TEST_MODE 3` (ramp test) once to find a usable PWM level, set `TEST_MODE 0`, flash again, `forget`, `train`.

---------------------------------------------------------------------------------------------------
## 1. Hardware

ESP32 DevKit (classic ESP32, "WiFi_BT N4xx", **no GPIO16/17**), L298N motor driver, HW-871 5-sensor IR board, two DC motors, 12 V supply.

| Part | Pin | ESP32 |
|---|---|---|
| L298N left | ENA / IN1 / IN2 | GPIO 21 / 19 / 18 |
| L298N right | IN3 / IN4 / ENB | GPIO 22 / 23 / 4 |
| HW-871 | OUT1 (leftmost) ... OUT5 (rightmost) | GPIO 25, 33, 32, 35, 34 |
| HW-871 | VCC | ESP32 3V3 (GPIO 34/35 are input-only, not 5 V tolerant) |
| L298N | 12 V in | supply + / battery |
| L298N | 5 V out | ESP32 5V/VIN (**disconnect while USB is plugged in**) |
| all | GND | common ground |
Remove the ENA/ENB jumpers on the L298N (the PWM goes there).

Hard-won hardware lessons:
1. **ENA/ENB wires were physically swapped** once (car would not leave the start). Fixed on the car. Code pins stay ENA=21, ENB=4.
2. **Power**: supply must be 12 V with current limit **~3 A** (it was set to 1 A, and 0.8 A earlier). Other teams run the same setup fine, so the problem is on our car.
   Suspects in order: thin/long power tether wires (voltage drop + drag on the car), L298N 5 V feed to the ESP32 dipping, no bulk capacitor, loose GND.
   Quick tests: (a) power the ESP32 from USB (12 V only to the L298N) and see if the resets stop; (b) 1000 uF electrolytic across the L298N 12 V input;
   (c) shorter/thicker wires; (d) watch the monitor for `BOOT last restart: BROWNOUT / power-on`.
3. The L298N drops ~2 V, so at 12 V in the motors see ~10 V max. Low PWM values are very weak and the wheels may stall from standstill.
4. Sensor board may be mounted slightly off-centre (seen in the demo video, not confirmed). If the car always drifts to one side, check this.
5. Sensor bit order: bit0 = leftmost, 1 = black (pin LOW). Log strings print bit0 first, so `11000` = LEFT sensors black = line is to the left, car drifted right.

---------------------------------------------------------------------------------------------------
## 2. Files (phase 1/)

| Path | What |
|---|---|
| `main/main.c` | startup: NVS, BLE, robot task on core 1 |
| `main/robot.c` | state machine IDLE, LEAVE_START, FOLLOW, NODE, TURN, UTURN, EXIT_CIRCLE, RECOVER, FINISHED; also TEST_MODE 2/3 |
| `main/maze.c / maze.h` | the map (graph), DFS exploration, Dijkstra, flash storage, solve-step logic |
| `main/config.h` | ALL pins and tuning values |
| `main/motors.c` | L298N via LEDC (8 bit, 1 kHz); `drive(left,right)`, `spin(dir,speed)` = one wheel forward, other backward |
| `main/sensors.c` | 5 IR sensors |
| `main/ble_link.c` | NimBLE GATT server "LineBot": service 7a1e0001-..., CMD 7a1e0002 (write), STATUS 7a1e0003 (notify) |
| `main/CMakeLists.txt` and **root `phase 1/CMakeLists.txt`** | **BOTH are needed** (root = project file, main = component with `INCLUDE_DIRS "."`). Missing one gave "does not contain CMakeLists.txt" / "undefined reference to app_main" |
| `sdkconfig`, `sdkconfig.defaults` | FREERTOS_HZ=1000 is required (ms timing) |
| `pc_app/maze_controller.py` | BLE command-line app (works on Windows and Mac) |
| `pc_app/maze_controller_live.py` | same + live map window (matplotlib). **Crashes on Windows** (`loop.add_reader` NotImplementedError). Should work on macOS/Linux, not re-tested by me |
| `pc_app/logs/` | run_*.log, map_*.png, livemap_*.png |
| `pc_app/last_path.json` | last shortest path received |
| `test/maze_sim/` | maze.c on the PC against simulated mazes: `./run.sh` and `./run2.sh` |
| `VERSION_NOTES_v1.23-v1.37.txt` | every version entry v1.23 to v1.37 (to copy into the .rtf version history) |
| `HANDOVER.md` | older, shorter handover (this file replaces it for reading) |

---------------------------------------------------------------------------------------------------
## 3. Setting up on the Mac

### 3.1 ESP-IDF v5.4.x (terminal, no VS Code needed)
```bash
mkdir -p ~/esp && cd ~/esp
git clone -b v5.4 --recursive https://github.com/espressif/esp-idf.git v5.4/esp-idf
cd v5.4/esp-idf && ./install.sh esp32
```
(Windows used C:\esp\v5.4.5\esp-idf. Any 5.4.x is fine.) Needs Xcode command line tools, cmake, python3 (the installer tells you what is missing).

### 3.2 Build and flash
```bash
. ~/esp/v5.4/esp-idf/export.sh
cd "<unzipped folder>/phase 1"
ls /dev/cu.*                       # find the port, e.g. /dev/cu.usbserial-0001 or /dev/cu.SLAB_USBtoUART
idf.py set-target esp32            # first time only
idf.py fullclean                   # if the build folder is old or you changed folders
idf.py -p /dev/cu.usbserial-0001 build flash monitor
```
- Exit the monitor with `Ctrl+]`. **Close the monitor before running the Python app.**
- If it hangs on "Connecting....", hold the BOOT button on the ESP32 until it starts writing.
- If no `/dev/cu.*` port appears: charge-only cable, or install the CP210x / CH340 driver for your board.
- Flash with the 12 V OFF and the L298N 5 V wire disconnected from the ESP32 (USB powers it).
- Good flash = every part says `Hash of data verified.` and ends `Hard resetting`.
- On Windows the same thing was: ESP-IDF terminal, `idf.py -p COM7 build flash monitor`. The VS Code buttons gave "[espIdf.flashDevice] Unhandled error" when the wrong folder was open or COM7 was held by a monitor.

### 3.3 Python app
```bash
cd "phase 1/pc_app"
python3 -m venv .venv
.venv/bin/pip install --upgrade pip
.venv/bin/pip install -r requirements.txt     # bleak>=0.22, matplotlib>=3.7
.venv/bin/python maze_controller.py           # or maze_controller_live.py for the live map
```
macOS: System Settings -> Privacy & Security -> Bluetooth -> allow Terminal (or iTerm / VS Code, whichever runs Python).
On a Mac the BLE "address" is a UUID, not a MAC; the app finds the car by name "LineBot", so you do not need it.
Do NOT pair the car in the Mac Bluetooth settings. The app connects by itself.

### 3.4 Running the car
Unplug USB, power from 12 V (current limit 3 A), connect the L298N 5 V to the ESP32, put the car in the start circle facing along the line.
Commands in the app: `forget` (erase saved map/path, always do this before training a new maze), `train`, `solve`, `stop`, `path`, `status`, `quit`.

---------------------------------------------------------------------------------------------------
## 4. How the firmware works

### 4.1 State machine (robot.c)
- IDLE: waiting for BLE command. TRAIN/SOLVE wait START_DELAY (1000 ms), then LEAVE_START.
- LEAVE_START: drive off the start circle until a normal line is found (START_TIMEOUT 6000 ms in v1.35+).
- FOLLOW: P controller on the 5-sensor line error (KP, speed NORMAL_SPEED, max FOLLOW_MAX_SPEED). Watches for nodes and dead ends.
  - Node trigger: side pair black (0b00011 or 0b11000), `readyForNode`, COOLDOWN_TIME 200 ms since the last node.
  - Lost line: if |lastError| >= DRIFT_ERR (0.9) it was drift (go to RECOVER); otherwise it is a dead end (U-turn).
- NODE: creep forward at SCAN_SPEED (NODE_TIME 130 + PIVOT_CREEP_TIME 50 + up to JUNCTION_EXTRA_CREEP_MAX 100 ms) to see which exits exist
  (left/straight/right), counts the creep as driving distance, asks maze.c what to do, then TURN / UTURN / continue.
- TURN: spinToLine (spin in place, one wheel forward and one backward at TURN_SPEED, stable on the line TURN_STABLE_TIME 30 ms), retryTurn if it missed,
  then `alignOnLine()` (v1.32: spin slowly until the line is centred for ALIGN_STABLE_TIME 70 ms, timeout 1500).
- EXIT_CIRCLE / circle detection: end circle = 70 % of samples with >= 4 black over END_CONFIRM_TIME, or all-black for CIRCLE_DRIVE_TIME (150 ms) while driving.
- RECOVER: sweeps left/right then full spin to find the line; `alignOnLine()` after finding it.
- FINISHED: after exploring everything and returning to the end circle prints `MAZE EXPLORED - every branch mapped, car is at the end circle`
  (via `maze_explored()`), computes the best path (Dijkstra) and stores it in NVS.
- TRAIN_MAX_TIME (180000 ms in v1.32+): after the END is found, stop exploring after this time and use the map so far. (v1.33 had 420000, rolled back; raise it if the real maze is big.)
- Turns ARE already spin-in-place (`spin()` = `drive(dir*speed, -dir*speed)`). Turn speed levers: TURN_SPEED 120, ALIGN_SPEED 80, ALIGN_STABLE_TIME 70.
  Suggested first try for faster turns: TURN_SPEED 140, ALIGN_SPEED 100, ALIGN_STABLE_TIME 50. Not applied yet (waiting on the speed test).

### 4.2 Map (maze.c)
- Nodes with x,y in ms of driving (no encoders; time = distance), exits N/E/S/W, `nbr`/`len` per exit.
- Recognising a known node: driving a known edge tells you the node; a new edge looks for a node near the estimated position with an unexplored exit pointing back (`findMatch`),
  tolerance MATCH_TOL_FRAC 0.35 (min 200, max 600 ms, MATCH_TOL_EDGE_FRAC 0.6). Handles `SPLIT` (junction driven over without seeing it) and `MISSED` (junction missed on a known line).
- Circles: `matchCircle` - a circle near the start is the start (CIRCLE_TOL_FRAC 0.30, 400..1000 ms), otherwise it is the END. A circle that later shows side lines is demoted to a junction and END is forgotten (v1.31: "NODE n was not a circle").
- Exploration: DFS. At a node take the unexplored exit by preference **Right > Straight > Left > Back** (v1.37: set `TRAIN_LEFT_FIRST 1` in config.h for Left > Straight > Right > Back).
  If no unexplored exit here, Dijkstra to the nearest node that has one (`plan`). `skip` mask: give up on a node after PLAN_MAX_TRIES 3 plans to it that never arrived ("GIVE UP on node") so a wrong map cannot loop forever.
- When everything is explored: route back to the END node, return 'D' (done), `maze_compute_best` = Dijkstra start -> end, stored in NVS (survives power-off until `forget`).
- Solve: `maze_solve_move` replays the stored path, with distance checks (a junction seen much too early = fake; a planned straight driven past = skipped).
- Which side first? **Right first** (v1.37 default). The left/right choice only changes ORDER; both explore everything.

### 4.3 Test modes (config.h TEST_MODE)
0 normal. 2 = left wheel 2 s, then right wheel 2 s at 130 (checks wiring/direction). **3 (new, v1.36) = both wheels forward 3 s each at PWM 70, 90, 110, 130, 150, 180, 220, repeating, prints the level.**

---------------------------------------------------------------------------------------------------
## 5. Config values (v1.37 in the zip)

| Name | v1.37 | Note |
|---|---|---|
| NORMAL_SPEED | 110 | line following. 70-90 in v1.32-v1.35 = too slow |
| SCAN_SPEED | 90 | creeping over junctions |
| TURN_SPEED | 120 | spin in place |
| FOLLOW_MAX_SPEED | 150 | |
| SEARCH_SPEED | 100 | RECOVER |
| KICK_SPEED | 160 | spin kick; START_KICK_TIME 0, FOLLOW_KICK 0 (kicks threw the car off the line) |
| KP / KI / KD | 35 / 0 / 0 | KP 35 tuned with speed 110 (GitHub 26 Nov). KP 18 was for speed 70 |
| DRIFT_ERR | 0.9 | |
| NODE_TIME / PIVOT_CREEP_TIME / JUNCTION_EXTRA_CREEP_MAX | 130 / 50 / 100 | |
| COOLDOWN_TIME / LOST_TIME | 200 / 120 | |
| START_TIMEOUT / START_DELAY | 6000 / 1000 | |
| TRAIN_MAX_TIME | 180000 | raise for a big maze |
| PLAN_MAX_TRIES | 3 | |
| ALIGN_ON / ALIGN_SPEED / ALIGN_STABLE_TIME / ALIGN_TIMEOUT | 1 / 80 / 70 / 1500 | |
| TRAIN_LEFT_FIRST | 0 | new v1.37 |
| TEST_MODE | 0 | 3 = ramp test |
(`PWM_FREQ_HZ 1000`, pins as in section 1.)

---------------------------------------------------------------------------------------------------
## 6. Version history of this session (what changed and why)

Full text is in `VERSION_NOTES_v1.23-v1.37.txt`. Short story:
- v1.23-v1.26: distance bookkeeping, missed-junction recovery, junction creep, calmer speeds (KP 18).
- v1.27/v1.28: start kick, FOLLOW kick, "MAZE EXPLORED" after returning to the end. **The kicks were wrong diagnoses** (the real cause was the swapped ENA/ENB wires).
- v1.29: speeds raised (wrong diagnosis again). v1.30: reverted, ENA/ENB pins unchanged (wires fixed physically).
- v1.31: kicks off; loop guard (`GIVE UP on node`); false-circle demotion. This fixed "mistook the start node for the end node" and the endless loop.
- v1.32: from the team 5 car: slower speeds + `alignOnLine()`. **The user's chosen best version for training** ("the best one for training").
- v1.33: node trigger needs centre sensor, HARD_CORRECT spin, LEFT_TRIM_PCT 92, TRAIN_MAX_TIME 420000, solve trusts plan. **Rolled back** (user did not want it) in v1.34.
- v1.34: = v1.32 code again.
- v1.35: speeds up (90/80/120/95), START_TIMEOUT 6000, because the car was too slow. (Was never rebuilt on the user's PC at the time it was checked.)
- v1.36: TEST_MODE 3 speed ramp.
- v1.37: speeds + KP back to the GitHub 26 Nov values, TEST_MODE 0, TRAIN_LEFT_FIRST. Simulator (run2.sh, heavy noise): shortest path found 327/1000 vs 236/1000 for the GitHub maze.c.

Decision on "train twice, once right-hand and once left-hand": **not recommended**. One full exploration already maps every branch; the preference only changes visiting order,
and a second run adds distance error and power-reset risk. A pure left-hand wall follower can loop forever on mazes with loops. Use a second run only as a retry
(set `TRAIN_LEFT_FIRST 1` if you want a different order).

---------------------------------------------------------------------------------------------------
## 7. What was tested and what was not

- Tested: simulator (`test/maze_sim`), gcc `-fsyntax-only` with stubs, many real runs up to v1.32-ish. The 23:12 run finished exploring the whole (lab) maze with 54 nodes but **solved it wrong** (map incorrect: false/duplicate nodes, training hit the 180 s limit).
  The v1.31 fixes (loop guard, false circle) came after.
- Tested on the car: v1.36 (v1.32 code + ramp mode) - user says it works but does not train properly (no details, no log yet). NOT tested on the car: v1.37 speeds/KP (110/90/150/100, KP 35), TRAIN_LEFT_FIRST.
- Reference run times: at 23:12 the first segment took 1678 ms with the same code that took 3169 ms later (and 12062 ms at 00:55) - the same code ran 2-7x slower on different tries = **supply/wiring**, not code.
- Solve reliability has NOT been checked ("we can check on solving later" - the user).

---------------------------------------------------------------------------------------------------
## 8. How to read a run log

Logs are saved by the app in `pc_app/logs/run_YYYYMMDD_HHMMSS.log` (+ `map_*.png`).
- `BOOT last restart: ...` first line after every reset: power-on, BROWNOUT, CRASH, WATCHDOG (code stuck), software restart, reset button. **A BOOT in the middle of a run = the ESP32 restarted = power problem.**
- `NODE id (x,y) exits=... new/known/loop/END -> move why`: first node should be corner A at ~0.8-1 s. If the first node is wrong, everything after is wrong.
- `SKIP drift (sensors ...)`: node trigger dropped as drift. `LOST drifted off / full spin`: lost the line. `WARN turn failed`, `TURN missed the line`.
- `SPLIT`, `MISSED`, `FIX`: map corrections. `GIVE UP on node n`: loop guard fired.
- `NODE n was not a circle (it has side lines), END forgotten`: false circle demoted.
- `MAZE EXPLORED`: the success message for training.
- The map and shortest path are stored in the ESP32's NVS (flash) until `forget`.

---------------------------------------------------------------------------------------------------
## 9. Troubleshooting table

| Symptom | Cause / fix |
|---|---|
| Car wheels spin but very slow, even in the air | firmware still old build / low PWM / supply. Rebuild + flash, run the ramp test (TEST_MODE 3), check supply (12 V, 3 A) |
| Car does not leave the start | wiring (ENA/ENB swap was this once), PWM too low from standstill, supply sag |
| `BOOT ... power-on/BROWNOUT/WATCHDOG` mid-run | power. USB-power the ESP32 as a test, add a 1000 uF cap, thicker/shorter wires |
| App: "Scanning for LineBot..." / connect then drop | press EN, close the serial monitor, toggle Bluetooth, **do not pair in OS settings**. Windows: use `maze_controller.py` (has `timeout=30.0` and `winrt={"use_cached_services": False}`) |
| Windows live app NotImplementedError | use `maze_controller.py` on Windows; the live one is for Mac/Linux |
| `.\.venv\Scripts\python` not found | the zips have no `.venv`: `python -m venv .venv` then `pip install -r requirements.txt` (Mac: `.venv/bin/python`) |
| CMake "does not appear to contain CMakeLists.txt" or undefined `app_main` | you need both CMakeLists (root + main) and a clean `build` (`idf.py fullclean`) |
| VS Code "[espIdf.flashDevice] Unhandled error" | open the `phase 1` folder, set port + target esp32 + UART, close monitors, Full Clean, Build first, then Flash. Or just use the terminal commands in 3.2 |
| PowerShell paste shows `>>` | pasted a multi-line command; send one line at a time |
| Car always veers to one side | check sensor board centring and motor trims; line sliding to the left sensors = car drifting right |

---------------------------------------------------------------------------------------------------
## 10. Demo-day plan (suggested order)

1. 12 V at 3 A limit, short thick wires. Flash v1.37 with `TEST_MODE 3`, car in the air then on the floor; note the PWM level where it drives well and whether `BOOT` shows a restart.
2. Set NORMAL/SCAN/FOLLOW_MAX (and KP if needed) accordingly; `TEST_MODE 0`; reflash.
3. `forget`, `train`. Watch the console for `MAZE EXPLORED`, check the map PNG against the physical maze (right-first order: Right > Straight > Left > Back so you can follow it visually).
4. `solve`. If the map was wrong, `forget` and train again (optional `TRAIN_LEFT_FIRST 1`).
5. Keep logs/PNGs for the report.

---------------------------------------------------------------------------------------------------
## 11. Team rules (from the earlier handover)

- Small changes only. **One version entry for every change** (VERSION_NOTES + the .rtf `embeddedPhase1_versionHistories.rtf`).
- **Do not push to GitHub without asking the team.** I (the assistant) have only read access and pushed nothing.
- Re-read files before editing: teammates edit too.
- GitHub repo has an outdated copy of this code (26 Nov, ~v1.26 line before my changes) and a `phase 1.zip`. Push v1.37 only when the team agrees.

---------------------------------------------------------------------------------------------------
## 12. Open tasks / deliverables

Firmware: find out why training fails on v1.36 (get the run log + map PNG from pc_app/logs, look for BOOT restarts, LOST/RECOVER loops, GIVE UP, wrong first node), then validate v1.37 on the car, solve reliability, speed/turn tuning after the ramp test, maybe a Windows-safe live map (rewrite `ainput` without `add_reader`), raise TRAIN_MAX_TIME for the bigger demo maze.
Course: update KiCad for phase 2, CAD diagrams, demo video, version-entry .rtf, **Phase 2 PCB due 2026-12-03**.

---------------------------------------------------------------------------------------------------
## 13. Reference car notes (team 5, for ideas, not copied wholesale)

Arduino Mega, left-hand rule, no PID, BASE_SPEED 63, spin-in-place corrections, strict centred alignment (70 ms stable) after turns, probe moves, END box = 260 ms continuous all black,
EEPROM path storage. Ideas taken: alignOnLine and slower speeds. Not taken: left-hand rule (fails on loops, and our map approach is needed to find the shortest path on a maze with loops).

---------------------------------------------------------------------------------------------------
## 14. Honest caveats

- v1.36 was run on the car and trains badly (cause unknown, needs the log). v1.37 is untested on the car.
- Several earlier speed/kick changes were wrong guesses; the proven root causes were the swapped ENA/ENB wires and the supply. Do not stack more software changes on a car that resets.
- The simulator's noise settings are harsh; its absolute numbers (327/1000) are only useful for comparing versions.
- Mac: BLE and flashing instructions above are standard and not run by me on a Mac.


---------------------------------------------------------------------------------------------------
## 15. v1.38 "zvey drive" (added 2026-11-28 ~02:00)

The user supplied `zvey_code.ino`, a fully working ESP32 maze car (selectable left/right hand rule, PD line following, tank turns, encoders, Bluetooth "MazeRobot").
v1.38 ports its DRIVING onto our project and keeps our commands and map. See VERSION_NOTES v1.38 for the list.
- `main/robot.c` is new (old one: `legacy/robot_v1.37.c`). States are only IDLE, LEAVE_START, FOLLOW, FINISHED; junction, turns, dead end and circle are blocking functions like in zvey's loop.
- All new numbers are `ZV_*` in `config.h`. zvey values: base 75, turn 160, boost 150/40 ms, Kp 20, Kd 35, blind spins 250/300 ms, turn timeout 4000, lockout 300, reverse 450, dead-end sweep 450.
  **Ours: ZV_BASE_SPEED 90 (not 75) because our car was weak.** Everything else is zvey's.
- zvey's pins are for ITS wiring (ENA 25, IN1 27, IN2 14, ENB 26, IN4 fwd 33, IN3 23; sensors 32,34,35,36,39; encoders 16/17). **Do not copy them**: our wiring is in section 1 and is unchanged. GPIO 16/17 do not exist on our ESP32 so there are no encoders; distance = driving time.
- `TEST_MODE 4` spins right 1 s, then left 1 s (left wheel forward + right wheel backward = right). Use it to check that the tank turn directions are correct BEFORE running train.
- Not copied: the hand rule (loops), L/R/B/E commands (we keep train/solve/forget/stop/path/status).
- NOT tested on the car and there is no simulator for the driving code. First checks: TEST_MODE 4, then `forget`, `train` on a short test track, read the log (`TANK TURN ...`, `SKIP no side branch`, `END BUBBLE detected`, `WARN turn: no line found`, `ERR line lost (drifted off the side)`).
- If v1.38 is worse than v1.37, go back to v1.37 (zip) - the map code is identical in both.

## 16. v1.39 live map (2026-11-28)
`pc_app/maze_controller_live.py` now runs on Windows too (run `.\.venv\Scripts\python maze_controller_live.py`; Mac: `.venv/bin/python maze_controller_live.py`). It draws every NODE line live (grey stubs = exits seen but not driven, orange ring = where the car is, blue shortest path at the end) and saves `logs/livemap_*.png`. Needs tkinter on Windows/Linux (included with python.org Python). Same commands as maze_controller.py. Not tested with a real car/PC yet.
