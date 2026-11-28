/*
robot.c  (v1.38 - "zvey drive", v1.41: junction + end detection back to our old v1.37 logic)
the driving of the working zvey_code.ino car, on our ESP-IDF project:
  - PD line following with the 9-step error table, a wheel is REVERSED when the
    correction is bigger than the base speed (the car steers by turning wheels backwards)
  - kick start (boost) when the wheels start from standing still
  - junction scan: drive forward, count side hits for 80 ms, stop, look again
  - tank turns: one wheel forward, the other backward at turnSpeed, 250 ms blind spin,
    then spin until the center sensor sees the line (gives up after 4 s)
  - dead end: 450 ms sweep, then a tank u-turn
  - end bubble: still 4+ sensors black after 300 ms of driving, back out, u-turn
what stays ours: TRAIN / SOLVE / FORGET / STOP / PATH / STATUS over BLE, and the map in maze.c
(explores EVERY branch with loops, Dijkstra shortest path, saved in flash). zvey's car only
used the hand rule, our map decides the turn at every junction.
The old robot.c (v1.37) is in legacy/robot_v1.37.c
*/
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_rom_sys.h"

#include "config.h"
#include "util.h"
#include "motors.h"
#include "sensors.h"
#include "maze.h"
#include "ble_link.h"
#include "robot.h"

typedef enum {
  ST_IDLE,
  ST_LEAVE_START,
  ST_FOLLOW,
  ST_FINISHED,
} robot_state_t;

static const char *STATE_NAMES[] = { "IDLE", "LEAVE_START", "FOLLOW", "FINISHED" };

typedef enum { MODE_TRAIN, MODE_SOLVE } run_mode_t;

static robot_state_t state = ST_IDLE;
static run_mode_t mode = MODE_TRAIN;

static bool isStopped = true;           // wheels not turning (next move gets the kick start)
static int lastError = 0;               // -4..4, like zvey
static uint32_t lastTurnTime = 0;       // no junction check for 300 ms after a turn
static uint32_t timeLost = 0;           // when the line disappeared (0 = we see it)
static uint32_t runStartTime = 0;

static uint32_t segMs = 0;              // ms driven on the line since the last node (our "distance")
static uint32_t lastDriveTick = 0;
static int solveStep = 0;
static uint32_t solveDriven = 0;
static bool readyForNode = false;      // saw a normal centered line since the last node
static bool circleSure = false;        // drove over all black for CIRCLE_DRIVE_TIME already
static uint32_t allBlackSince = 0;

static void enter(robot_state_t next) {
  if (next == state) return;
  state = next;
  if (next != ST_FOLLOW)
    link_send("STATE %s", STATE_NAMES[next]);
}

// sensors: bit0 = far left ... bit4 = far right, 1 = black
#define S_L2(s) (((s) >> 0) & 1)
#define S_L1(s) (((s) >> 1) & 1)
#define S_C(s)  (((s) >> 2) & 1)
#define S_R1(s) (((s) >> 3) & 1)
#define S_R2(s) (((s) >> 4) & 1)

static int blackCount(uint8_t s) {
  int n = 0;
  for (int i = 0; i < 5; i++) n += (s >> i) & 1;
  return n;
}

// motors with the kick start of zvey's setMotors()
static void setM(int left, int right) {
  if (isStopped && (left != 0 || right != 0)) {
    drive(left >= 0 ? ZV_BOOST_SPEED : -ZV_BOOST_SPEED, right >= 0 ? ZV_BOOST_SPEED : -ZV_BOOST_SPEED);
    delay_ms(ZV_BOOST_TIME);
    isStopped = false;
  }
  drive(constrain(left, -255, 255), constrain(right, -255, 255));
  if (left == 0 && right == 0) isStopped = true;
}

static void stopM(void) {
  stopCar();
  isStopped = true;
}

static void countDriving(void) {
  uint32_t now = millis();
  if (now - lastDriveTick < 20) segMs += now - lastDriveTick;
  lastDriveTick = now;
}

static void afterManeuver(void) {
  readyForNode = false;                 // v1.41: wait for a centered line before the next node
  circleSure = false;
  allBlackSince = 0;
  lastError = 0;
  timeLost = 0;
  segMs = 0;
  lastDriveTick = millis();
  lastTurnTime = millis();
}

// spin (dir 1 = right/clockwise, -1 = left) until the center sensor is on a line.
// blindMs: spin at least this long first (to get off the line we are on),
// skip: lines to let pass. gives up after ZV_TURN_TIMEOUT
static bool spinToCenter(int dir, uint32_t blindMs, int skip) {
  setM(dir * ZV_TURN_SPEED, -dir * ZV_TURN_SPEED);
  uint32_t t0 = millis();
  bool seenWhite = false;
  bool ok = false;

  while (true) {
    uint32_t el = millis() - t0;
    if (link_stop_requested()) break;
    if (el > ZV_TURN_TIMEOUT) {
      link_send("WARN turn: no line found in %d ms", ZV_TURN_TIMEOUT);
      break;
    }
    uint8_t s = readLine();
    if (el >= blindMs) {
      if (!S_C(s)) {
        seenWhite = true;
      } else if (seenWhite) {
        if (skip > 0) {
          skip--;
          seenWhite = false;
        } else {
          ok = true;
          break;
        }
      } else if (blindMs == 0 && el > 40) {
        // started on the line and never left it: keep spinning until it has gone white once
      }
    }
    delay_ms(1);
  }
  stopM();
  delay_ms(100);
  return ok;
}

static void tankTurn(int dir) {
  link_send("TANK TURN %s", dir > 0 ? "RIGHT" : "LEFT");
  spinToCenter(dir, ZV_TURN_BLIND, 0);
}

// u-turn: dir = the way to spin, skip = side branches to pass on the way round
static void uTurn(int dir, int skip) {
  link_send("TANK U-TURN %s", dir > 0 ? "CLOCKWISE" : "COUNTER-CLOCKWISE");
  spinToCenter(dir, ZV_UTURN_BLIND, skip);
}

// end bubble / start circle reached: back out then turn round
static void backOutAndTurn(void) {
  link_send("BACKING OUT of the circle");
  setM(-ZV_BASE_SPEED, -ZV_BASE_SPEED);
  uint32_t t0 = millis();
  while (millis() - t0 < ZV_REVERSE_TIME && !link_stop_requested()) delay_ms(1);
  stopM();
  delay_ms(200);
  uTurn(1, 0);
}

// ---------------------------------------------------------------------------------------------
// commands

static void startRun(run_mode_t m) {

  mode = m;
  solveStep = 0;
  solveDriven = 0;
  isStopped = true;

  if (m == MODE_TRAIN) {
    maze_reset();
    link_send("RUN TRAIN");
  } else {
    link_send("RUN SOLVE %d %s", maze_best_len(), maze_best());
  }

  delay_ms(START_DELAY);
  afterManeuver();
  runStartTime = millis();
  enter(ST_LEAVE_START);
}

static const char *resetReason(void) {
  switch (esp_reset_reason()) {
    case ESP_RST_POWERON:  return "power-on";
    case ESP_RST_BROWNOUT: return "BROWNOUT (supply voltage dipped)";
    case ESP_RST_PANIC:    return "CRASH (panic, see serial monitor)";
    case ESP_RST_TASK_WDT:
    case ESP_RST_INT_WDT:
    case ESP_RST_WDT:      return "WATCHDOG (code stuck)";
    case ESP_RST_SW:       return "software restart";
    case ESP_RST_EXT:      return "reset button";
    default:               return "other";
  }
}

static void sendStatus(void) {
  link_send("STATUS %s %s path=%s",
            STATE_NAMES[state],
            mode == MODE_TRAIN ? "TRAIN" : "SOLVE",
            maze_best_len() > 0 ? maze_best() : "-");
  link_send("BOOT last restart: %s, up %lu s", resetReason(), (unsigned long)(millis() / 1000));
}

static void handleCommands(void) {

  robot_cmd_t cmd;

  while (link_get_command(&cmd)) {

    switch (cmd) {

      case CMD_TRAIN:
        if (state != ST_IDLE) link_send("ERR busy, send STOP first");
        else startRun(MODE_TRAIN);
        break;

      case CMD_SOLVE:
        if (state != ST_IDLE) link_send("ERR busy, send STOP first");
        else if (maze_best_len() == 0) link_send("ERR no path yet, run TRAIN first");
        else startRun(MODE_SOLVE);
        break;

      case CMD_PATH:
        link_send("PATH RAW %s", maze_raw());
        link_send("PATH BEST %s", maze_best());
        if (state == ST_IDLE)
          maze_send_map();
        break;

      case CMD_STATUS:
        sendStatus();
        break;

      case CMD_FORGET:
        if (state != ST_IDLE) link_send("ERR busy, send STOP first");
        else {
          maze_forget();
          link_send("FORGOTTEN: saved path and map erased, send TRAIN");
        }
        break;
    }
  }
}

// ---------------------------------------------------------------------------------------------
// line following (zvey: PD, error -4..4, wheels may reverse)

static void followLine(uint8_t s) {

  int L2 = S_L2(s), L1 = S_L1(s), C = S_C(s), R1 = S_R1(s), R2 = S_R2(s);
  int error = lastError;

  if      (L2 && !L1) error = -4;
  else if (L2 && L1)  error = -3;
  else if (L1 && !C)  error = -2;
  else if (L1 && C)   error = -1;
  else if (R2 && !R1) error = 4;
  else if (R2 && R1)  error = 3;
  else if (R1 && !C)  error = 2;
  else if (R1 && C)   error = 1;
  else if (C)         error = 0;

  int errorDiff = error - lastError;
  lastError = error;

  int base = ZV_BASE_SPEED;
  if (mode == MODE_SOLVE) base += SOLVE_SPEED_BOOST;

  int correction = (int)(ZV_KP * error + ZV_KD * errorDiff);

  setM(base + correction, base - correction);   // a negative value = that wheel runs backwards
  countDriving();
}

// ---------------------------------------------------------------------------------------------
// junction

static char solveMove(bool left, bool straight, bool right) {
  int before = solveStep;
  uint32_t driven = solveDriven + segMs;
  char m = maze_solve_move(&solveStep, left, straight, right, driven);
  solveDriven = (solveStep != before) ? 0 : driven;
  return m;
}

// v1.41: our old (v1.37) junction + end detection, the zvey turns stay.
// we get here when a side pair is black (or all black for a while). read again to make sure,
// creep forward at SCAN_SPEED and collect the branches, then look at what is ahead.
// end circle = still (nearly) all black after the creep: 70% of readings 4+ black

static void junction(uint8_t first) {

  uint32_t seg = segMs;                   // distance to this junction
  readyForNode = false;

  bool left = false, right = false, straight = false, circle = false;
  uint8_t after;

  if (circleSure) {
    circleSure = false;
    circle = true;
    after = ALL_BLACK;
    stopM();

  } else {

    delay_ms(NODE_CONFIRM_TIME);
    uint8_t again = readLine();
    left = leftBranch(first) && leftBranch(again);
    right = rightBranch(first) && rightBranch(again);

    if (!left && !right) {
      lastDriveTick = millis();           // just noise, keep following
      return;
    }

    // creep forward and see which branches there are
    setM(SCAN_SPEED, SCAN_SPEED);
    uint32_t scanStart = millis();
    while (millis() - scanStart < NODE_TIME) {
      if (link_stop_requested()) return;
      uint8_t r = readLine();
      if (leftBranch(r)) left = true;
      if (rightBranch(r)) right = true;
    }

    // a bit more so the wheels are in the middle of the intersection
    delay_ms(PIVOT_CREEP_TIME);
    after = readLine();

    // still on the junction square? keep creeping so "straight" is read past it
    uint32_t extraStart = millis();
    while ((after & CENTER_MASK) && after != ALL_BLACK &&
           (leftBranch(after) || rightBranch(after)) &&
           millis() - extraStart < JUNCTION_EXTRA_CREEP_MAX) {
      if (link_stop_requested()) return;
      after = readLine();
      if (leftBranch(after)) left = true;
      if (rightBranch(after)) right = true;
    }

    // still all black = circle, or we havent passed the cross line yet. keep creeping and
    // count: a circle stays (nearly) all black, a crossing line is gone by now
    if (after == ALL_BLACK) {
      int samples = 0, black = 0;
      uint32_t confirmStart = millis();
      while (millis() - confirmStart < END_CONFIRM_TIME) {
        uint8_t r = readLine();
        samples++;
        if (blackCount(r) >= 4) black++;
        after = r;
        delay_ms(2);
      }
      circle = samples > 0 && black * 10 >= samples * 7;   // 70% of readings
      if (circle) after = ALL_BLACK;
    }

    brakeCar();
    isStopped = true;
  }

  if (circle) {
    left = right = false;
    link_send("END BUBBLE detected");
  } else {
    straight = (after & MIDDLE_MASK) != 0;   // past the cross line, black in the middle = line continues
  }

  char move;

  if (mode == MODE_SOLVE) {
    if (circle) {
      enter(ST_FINISHED);
      return;
    }
    move = solveMove(left, straight, right);

  } else {

    uint8_t rel = 0;
    if (left)     rel |= 1 << REL_L;
    if (straight) rel |= 1 << REL_S;
    if (right)    rel |= 1 << REL_R;

    maze_arrive(rel, circle, seg);

    if (maze_goal_found() && millis() - runStartTime > TRAIN_MAX_TIME) {
      link_send("WARN training time limit reached, using the map built so far");
      move = 'D';
    } else {
      move = maze_next_move();
    }

    if (move == 'D') {
      enter(ST_FINISHED);
      return;
    }

    if (circle) {
      backOutAndTurn();
      afterManeuver();
      return;
    }
  }

  if (move == 'S') {
    setM(ZV_BASE_SPEED, ZV_BASE_SPEED);
    delay_ms(150);
  } else if (move == 'L') {
    tankTurn(-1);
  } else if (move == 'R') {
    tankTurn(1);
  } else {
    // 'B' at a junction: spin to the side with no branch so we dont stop on a side line
    if (!right)     uTurn(1, 0);
    else if (!left) uTurn(-1, 0);
    else            uTurn(1, 1);
  }

  afterManeuver();
}

// line gone. sweep toward the last error; found again = carry on, not found = dead end (or drifted off)
static void lineLost(void) {

  int dir = lastError < 0 ? -1 : 1;
  bool drift = abs(lastError) >= 3;       // the line slid off the side: not a dead end
  uint32_t limit = drift ? ZV_DRIFT_SWEEP : ZV_DEAD_END_SWEEP;

  uint32_t t0 = millis();
  setM(dir * ZV_TURN_SPEED, -dir * ZV_TURN_SPEED);

  while (millis() - t0 < limit) {
    if (link_stop_requested()) return;
    if (readLine() != 0) {                 // found it again
      stopM();
      timeLost = 0;
      lastDriveTick = millis();
      return;
    }
    delay_ms(1);
  }

  stopM();
  delay_ms(100);
  timeLost = 0;

  if (drift) {
    link_send("ERR line lost (drifted off the side), stopping");
    enter(ST_IDLE);
    return;
  }

  if (mode == MODE_SOLVE) {
    link_send("ERR line lost while solving, stopping");
    enter(ST_IDLE);
    return;
  }

  // dead end
  maze_arrive(0, false, segMs);
  char move = maze_next_move();
  if (move == 'D') {
    enter(ST_FINISHED);
    return;
  }
  uTurn(dir, 0);
  afterManeuver();
}

// ---------------------------------------------------------------------------------------------
// states

static void stIdle(void) {
  if (!isStopped) stopM();
}

// start circle: drive straight until a normal line is under the car
static void stLeaveStart(void) {

  uint8_t s = readLine();

  if (s != 0 && s != ALL_BLACK && !leftBranch(s) && !rightBranch(s)) {
    lastError = 0;
    lastTurnTime = millis();               // 300 ms without junction checks, like zvey
    lastDriveTick = millis();
    segMs = 0;
    enter(ST_FOLLOW);
    return;
  }

  setM(ZV_BASE_SPEED, ZV_BASE_SPEED);
  countDriving();

  if (millis() - runStartTime > START_TIMEOUT) {
    stopM();
    link_send("ERR could not find the line leaving the start");
    enter(ST_IDLE);
  }
}

static void stFollow(void) {

  uint8_t s = readLine();
  int b = blackCount(s);

  if (b > 0) timeLost = 0;

  // v1.41 old (v1.37) trigger: all black for a while while driving = a circle (works even when
  // node checks are paused, the end circle is often right after a corner)
  if (s == ALL_BLACK) {
    if (allBlackSince == 0)
      allBlackSince = millis();
    else if (millis() - allBlackSince >= CIRCLE_DRIVE_TIME) {
      allBlackSince = 0;
      circleSure = true;
      junction(s);
      return;
    }
  } else {
    allBlackSince = 0;
  }

  // normal centered line again = ready for the next node
  if (normalLine(s))
    readyForNode = true;

  // a side pair black (11000 / 00011), after a centered line and not right after a turn
  if (readyForNode &&
      millis() - lastTurnTime > (ZV_TURN_LOCKOUT > COOLDOWN_TIME ? ZV_TURN_LOCKOUT : COOLDOWN_TIME) &&
      (leftBranch(s) || rightBranch(s))) {
    junction(s);
    return;
  }

  if (b == 0) {
    if (timeLost == 0) timeLost = millis();
    // short gap in the tape: keep going straight a moment before sweeping
    if (millis() - timeLost > ZV_LOST_TIME)
      lineLost();
    else
      countDriving();
    return;
  }

  followLine(s);
}

static void stFinished(void) {

  stopM();
  uint32_t runTime = millis() - runStartTime;

  if (mode == MODE_TRAIN) {

    if (!maze_goal_found()) {
      link_send("ERR explored everything but never found the end circle");
    } else if (!maze_compute_best()) {
      link_send("ERR no route from start to end in the map");
    } else {
      bool saved = maze_save();
      if (maze_explored())
        link_send("MAZE EXPLORED - every branch mapped, car is at the end circle");
      link_send("PATH RAW %s", maze_raw());
      link_send("PATH BEST %s", maze_best());
      link_send("TRAIN_DONE time=%lu ms best=%d moves%s",
                (unsigned long)runTime, maze_best_len(),
                saved ? "" : " (not saved to flash)");
    }
    maze_send_map();

  } else {
    link_send("SOLVE_DONE time=%lu ms steps=%d/%d",
              (unsigned long)runTime, solveStep, maze_best_len());
  }

  enter(ST_IDLE);
}

// ---------------------------------------------------------------------------------------------
// wiring tests (TEST_MODE in config.h)

static void sensorTest(void) {
  while (1) {
    uint8_t s = readLine();
    printf("L ");
    for (int i = 0; i < 5; i++) printf("%d ", (s >> i) & 1);
    printf("R\n");
    delay_ms(200);
  }
}

// both wheels forward at rising PWM levels
static void rampTest(void) {
  static const int levels[] = { 70, 90, 110, 130, 150, 180, 220 };
  while (1) {
    for (unsigned i = 0; i < sizeof(levels) / sizeof(levels[0]); i++) {
      printf("BOTH wheels forward at %d\n", levels[i]);
      drive(levels[i], levels[i]);
      delay_ms(3000);
      stopCar();
      delay_ms(1500);
    }
  }
}

static void motorTest(void) {
  while (1) {
    printf("LEFT wheels forward\n");
    drive(130, 0);
    delay_ms(2000);
    stopCar();
    delay_ms(1000);

    printf("RIGHT wheels forward\n");
    drive(0, 130);
    delay_ms(2000);
    stopCar();
    delay_ms(1000);
  }
}

// v1.38: tank turn test. spins right 1 s, left 1 s (one wheel forward, the other backward)
static void spinTest(void) {
  while (1) {
    printf("SPIN RIGHT (left wheel forward, right wheel backward)\n");
    setM(ZV_TURN_SPEED, -ZV_TURN_SPEED);
    delay_ms(1000);
    stopM();
    delay_ms(1000);

    printf("SPIN LEFT (left wheel backward, right wheel forward)\n");
    setM(-ZV_TURN_SPEED, ZV_TURN_SPEED);
    delay_ms(1000);
    stopM();
    delay_ms(1000);
  }
}

void robot_task(void *arg) {

  motors_init();
  sensors_init();

  if (TEST_MODE == 1) sensorTest();
  if (TEST_MODE == 2) motorTest();
  if (TEST_MODE == 3) rampTest();
  if (TEST_MODE == 4) spinTest();

  if (maze_load())
    link_send("READY stored path %s", maze_best());
  else
    link_send("READY no stored path");

  while (1) {

    if (link_stop_requested()) {
      link_clear_stop();
      stopM();
      enter(ST_IDLE);
      link_send("STOPPED");
    }

    handleCommands();

    switch (state) {
      case ST_IDLE:        stIdle();       break;
      case ST_LEAVE_START: stLeaveStart(); break;
      case ST_FOLLOW:      stFollow();     break;
      case ST_FINISHED:    stFinished();   break;
    }

    vTaskDelay(1);
  }
}
