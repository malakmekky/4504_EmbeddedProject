/*
robot.c
state machine for the car
TRAIN: drives around and maps the maze (maze.c picks where to go at every node)
SOLVE: runs the shortest path we saved, one move per node
states: IDLE -> LEAVE_START -> FOLLOW -> NODE -> TURN/UTURN -> FOLLOW ...
line lost -> RECOVER, STOP from the app -> IDLE
*/
#include <math.h>
#include <stdbool.h>
#include <stdio.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"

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
  ST_NODE,
  ST_TURN,
  ST_UTURN,
  ST_EXIT_CIRCLE,
  ST_RECOVER,
  ST_FINISHED,
} robot_state_t;

static const char *STATE_NAMES[] = {
  "IDLE", "LEAVE_START", "FOLLOW", "NODE", "TURN", "UTURN", "EXIT_CIRCLE", "RECOVER", "FINISHED"
};

typedef enum { MODE_TRAIN, MODE_SOLVE } run_mode_t;

// state

static robot_state_t state = ST_IDLE;
static bool stateFirst = true;         // first loop in a new state
static run_mode_t mode = MODE_TRAIN;

static bool readyForNode = false;
static bool turnCompleted = false;
static uint32_t lastNodeTime = 0;
static uint32_t lastTurnTime = 0;
static uint32_t lineLostTime = 0;
static uint32_t runStartTime = 0;

static int lastTurnDirection = 1;
static float lastError = 0;

// distance = time we were actually driving on the line
static uint32_t segMs = 0;
static uint32_t lastDriveTick = 0;

static uint8_t nodeFirstReading = 0;   // reading that got us into NODE
static int turnDir = 1;                // 1 = right, -1 = left
static int turnSkip = 0;               // how many lines to skip in a uturn
static bool uturnFromDeadEnd = false;  // dead end or missed corner

static int solveStep = 0;              // which step of the path we're on
static uint32_t avgTurn90 = TURN90_GUESS_MS;
static int turnsLearned = 0;           // 90 deg turns timed so far (avgTurn90 is a guess before that)
static uint32_t solveDriven = 0;       // solving: ms driven since the last step of the path
static bool afterRecover = false;      // just found the line again after losing it
static uint32_t allBlackSince = 0;     // driving over all black since when (0 = not)
static bool circleSure = false;        // all black long enough while driving = a circle

// pid
static float integral = 0;
static float prevError = 0;
static float iTerm = 0, dTerm = 0;
static uint32_t lastPidTime = 0;

// recover
static bool driftLoss = false;
static bool waitingRetry = false;
static uint32_t searchStart = 0, centerStart = 0, failedAt = 0;
static int searchTries = 0;

// exit circle
static bool backOnLine = false;
static uint32_t phaseStart = 0;

// helpers

static void enter(robot_state_t next) {

  if (next == state)
    return;

  state = next;
  stateFirst = true;

  // these happen at every node and already print their own stuff
  if (next != ST_FOLLOW && next != ST_NODE && next != ST_TURN)
    link_send("STATE %s", STATE_NAMES[next]);
}

static void pidReset(void) {
  integral = 0;
  prevError = 0;
  iTerm = 0;
  dTerm = 0;
  lastPidTime = millis();
}

// adds driving time to the current segment
static void countDriving(void) {
  uint32_t now = millis();
  if (now - lastDriveTick < 20)        // skip gaps (stopped / searching)
    segMs += now - lastDriveTick;
  lastDriveTick = now;
}

static void afterManeuver(void) {
  allBlackSince = 0;
  circleSure = false;
  readyForNode = false;
  afterRecover = false;
  lastNodeTime = millis();
  lineLostTime = 0;
  lastError = 0;
  segMs = 0;
  lastDriveTick = 0;
  pidReset();
}

// spin until the center sensor is on a line, skipping `skip` lines first
// (turn90 from phase 0, plus skipping so a uturn doesnt stop on a side branch)
static bool spinLinePassed = false;     // last spinToLine went over a line without stopping on it

static bool spinToLineAt(int dir, int skip, uint32_t maxTime, uint32_t *elapsed, int speed) {

  bool onLine = readLine() & CENTER_MASK;   // are we still on the old line?
  bool leftOldLine = !onLine;
  uint32_t whiteSince = 0;
  int lines = 0;

  stopCar();
  delay_ms(60);

  // kick to get it spinning
  spin(dir, KICK_SPEED);
  delay_ms(KICK_TIME);

  spin(dir, speed);

  uint32_t start = millis();
  uint32_t stableTime = 0;
  spinLinePassed = false;

  while (millis() - start < maxTime) {

    if (link_stop_requested()) {
      stopCar();
      return false;
    }

    bool center = readLine() & CENTER_MASK;
    uint32_t now = millis();

    if (!center) {
      if (onLine || whiteSince == 0)
        whiteSince = now;
      onLine = false;
      leftOldLine = true;
      stableTime = 0;
      continue;
    }

        // center on black: if we were off the line long enough its a new line,
        // otherwise its just flicker, restart the timer (same as phase 0)
    if (!onLine && leftOldLine && now - whiteSince >= LINE_GAP_MS) {
      lines++;
      spinLinePassed = true;
      stableTime = now;
    } else if (stableTime == 0) {
      stableTime = now;
    }
    onLine = true;

    if (lines == skip + 1 && stableTime != 0 &&
        now - start > MIN_TURN_TIME &&
        now - stableTime > TURN_STABLE_TIME) {

      *elapsed = now - start;
      brakeCar();
      delay_ms(70);

      lastTurnTime = millis();
      turnCompleted = true;
      return true;
    }
  }

  stopCar();
  return false;
}

static bool spinToLine(int dir, int skip, uint32_t maxTime, uint32_t *elapsed) {
  return spinToLineAt(dir, skip, maxTime, elapsed, TURN_SPEED);
}

// a turn didnt find its line. instead of a full 360 search (which stops on whatever
// line comes first, so the map thinks we're on a line we're not), go back to where
// the turn should have ended:
//   - it never got to a line: it was just slow, keep spinning the same way
//   - it went over a line without stopping on it: spun past it, come back slowly
//     the other way, the first line we hit is the one we wanted
// the car hasnt moved off the junction, so the map is still right
static bool retryTurn(int dir, uint32_t *elapsed) {
  bool passed = spinLinePassed;
  link_send("TURN missed the line (%s), %s", passed ? "spun past it" : "never reached it",
            passed ? "going back slowly" : "keep turning");
  if (passed)
    return spinToLineAt(-dir, 0, MAX_TURN_TIME, elapsed, SEARCH_SPEED);
  return spinToLineAt(dir, 0, MAX_TURN_TIME, elapsed, TURN_SPEED);
}

// v1.32 (idea from the team 5 reference car): after a turn or after finding the line again,
// turn in place until the line is centered under the car and stays there, THEN follow it.
// without this the car starts following while it still points a bit off, and loses the line again
static void alignOnLine(void) {

  if (!ALIGN_ON)
    return;

  uint32_t t0 = millis();
  uint32_t stableSince = 0;

  while (millis() - t0 < ALIGN_TIMEOUT) {

    if (link_stop_requested()) {
      stopCar();
      return;
    }

    uint8_t s = readLine();

    if (normalLine(s)) {                 // line is under the middle
      if (stableSince == 0) {
        stableSince = millis();
        stopCar();
      }
      if (millis() - stableSince >= ALIGN_STABLE_TIME)
        break;
      delay_ms(1);
      continue;
    }

    stableSince = 0;

    float e;
    if (s != ALL_BLACK && lineError(s, &e)) {
      int dir = e < 0 ? -1 : 1;          // line on the left -> turn left
      lastTurnDirection = dir;
      spin(dir, ALIGN_SPEED);
    } else {
      spin(lastTurnDirection, ALIGN_SPEED);
    }
    delay_ms(1);
  }

  stopCar();
}

static void startRun(run_mode_t m) {

  mode = m;
  solveStep = 0;
  solveDriven = 0;
  afterRecover = false;
  searchTries = 0;
  turnCompleted = false;
  lastTurnDirection = 1;

  if (m == MODE_TRAIN) {
    maze_reset();
    link_send("RUN TRAIN");
  } else {
    link_send("RUN SOLVE %d %s", maze_best_len(), maze_best());
  }

  delay_ms(START_DELAY);

  afterManeuver();

  // v1.27: kick forward so the wheels start moving from standing still
  if (START_KICK_TIME > 0) {
    drive(KICK_SPEED, KICK_SPEED);
    delay_ms(START_KICK_TIME);
  }

  runStartTime = millis();
  enter(ST_LEAVE_START);
}

// why the esp restarted last (sent with STATUS bc the app usually
// isnt connected yet when it boots)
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

// line following (pid)

static void followLine(uint8_t s) {

  float error;
  if (!lineError(s, &error))
    return;

  lastError = error;

  if (error < -0.3f)
    lastTurnDirection = -1;
  else if (error > 0.3f)
    lastTurnDirection = 1;

  // P every loop, I and D at a fixed rate (KI = KD = 0 so its the same as phase 0)
  uint32_t now = millis();
  if (now - lastPidTime >= PID_PERIOD_MS) {

    float dt = (now - lastPidTime) / 1000.0f;
    if (dt > 0.1f) dt = PID_PERIOD_MS / 1000.0f;   // dont spike after a pause

    integral += error * dt;
    if (integral > INTEGRAL_LIMIT) integral = INTEGRAL_LIMIT;
    if (integral < -INTEGRAL_LIMIT) integral = -INTEGRAL_LIMIT;

    iTerm = KI * integral;
    dTerm = KD * (error - prevError) / dt;

    prevError = error;
    lastPidTime = now;
  }

  int correction = (int)(KP * error + iTerm + dTerm);

  int base = NORMAL_SPEED;
  int maxSpeed = FOLLOW_MAX_SPEED;
  if (mode == MODE_SOLVE) {
    base += SOLVE_SPEED_BOOST;
    maxSpeed += SOLVE_SPEED_BOOST;
  }

  drive(constrain(base + correction, 0, maxSpeed),
        constrain(base - correction, 0, maxSpeed));

  countDriving();
}

// states

static void stIdle(void) {
  if (stateFirst) {
    stateFirst = false;
    stopCar();
  }
}

// drive straight out of the start circle until we see a normal line
static void stLeaveStart(void) {

  uint8_t s = readLine();

  // out of the circle and theres a line under us
  // (doesnt need to be centered, pid fixes that)
  if (s != 0 && s != ALL_BLACK && !leftBranch(s) && !rightBranch(s)) {
    readyForNode = normalLine(s);
    lastNodeTime = millis();
    pidReset();
    enter(ST_FOLLOW);
    return;
  }

  drive(SCAN_SPEED, SCAN_SPEED);
  countDriving();

  if (millis() - runStartTime > START_TIMEOUT) {
    stopCar();
    link_send("ERR could not find the line leaving the start");
    enter(ST_IDLE);
  }
}

static void stFollow(void) {

  // v1.28 kick, off by default (FOLLOW_KICK 0) since v1.31
  if (stateFirst) {
    stateFirst = false;
    if (FOLLOW_KICK && readLine() != 0) {
      drive(KICK_SPEED, KICK_SPEED);
      delay_ms(KICK_TIME);
    }
  }

  uint8_t s = readLine();

  // lost the line
  if (s == 0) {

    stopCar();

    // ignore right after a turn
    if (turnCompleted && millis() - lastTurnTime < TURN_PROTECTION_TIME) {
      lineLostTime = 0;
      return;
    }

    if (lineLostTime == 0)
      lineLostTime = millis();

    if (millis() - lineLostTime >= LOST_TIME) {

      lineLostTime = 0;
      readyForNode = false;

      if (fabsf(lastError) >= DRIFT_ERR) {
        enter(ST_RECOVER);             // drifted off the side
      } else {
        turnDir = lastTurnDirection;   // line ended = dead end
        turnSkip = 0;
        uturnFromDeadEnd = true;
        enter(ST_UTURN);
      }
    }
    return;
  }

  lineLostTime = 0;

  // all black for a while while driving = we're in a circle. this works even when
  // node checks are paused (right after a turn, the end circle is often just after
  // the last corner and the car drove straight through it). a crossing line is
  // only under the bar for a moment
  if (s == ALL_BLACK) {
    if (allBlackSince == 0)
      allBlackSince = millis();
    else if (millis() - allBlackSince >= CIRCLE_DRIVE_TIME) {
      allBlackSince = 0;
      circleSure = true;
      nodeFirstReading = s;
      enter(ST_NODE);
      return;
    }
  } else {
    allBlackSince = 0;
  }

  // normal line again, ready for the next node
  if (normalLine(s)) {
    readyForNode = true;
    afterRecover = false;
  }

  // found the line again right on a crossing (both sides black): thats a junction,
  // dont drive over it just because we havent seen a normal line yet
  if (!readyForNode && afterRecover && leftBranch(s) && rightBranch(s)) {
    afterRecover = false;
    nodeFirstReading = s;
    enter(ST_NODE);
    return;
  }

  if (readyForNode &&
      millis() - lastNodeTime > COOLDOWN_TIME &&
      (leftBranch(s) || rightBranch(s))) {
    nodeFirstReading = s;
    enter(ST_NODE);
    return;
  }

  followLine(s);
}

// solving: next move from the saved path (maze.c also checks the distances so a missed
// or fake junction doesnt throw the whole path off)
static char solveMove(bool left, bool straight, bool right) {
  int before = solveStep;
  uint32_t driven = solveDriven + segMs;
  char m = maze_solve_move(&solveStep, left, straight, right, driven);
  solveDriven = (solveStep != before) ? 0 : driven;
  return m;
}

// check the intersection then decide (map when training, saved path when solving)
static void stNode(void) {

  stateFirst = false;

  // where the line was just before we saw the "branch" (for the drift check below)
  float errBefore = lastError;
  uint32_t creepStart = 0;               // when the creep over the intersection started (0 = no creep)
  uint32_t creepMs = 0;                  // how long we crept (this is driving distance too)

  // read again to make sure
  uint8_t first = nodeFirstReading;
  delay_ms(NODE_CONFIRM_TIME);
  uint8_t again = readLine();

  bool left = leftBranch(first) && leftBranch(again);
  bool right = rightBranch(first) && rightBranch(again);
  bool circle = false;
  uint8_t after = again;

  if (circleSure) {
    // we already drove over all black for a while: its a circle, dont creep further
    circleSure = false;
    circle = true;
    left = right = false;
    after = ALL_BLACK;

  } else {

    if (!left && !right) {
      enter(ST_FOLLOW);                // just noise
      return;
    }

    // creep forward and see which branches there are
    drive(SCAN_SPEED, SCAN_SPEED);
    uint32_t scanStart = millis();
    creepStart = scanStart;

    while (millis() - scanStart < NODE_TIME) {

      if (link_stop_requested())
        return;

      uint8_t r = readLine();
      if (leftBranch(r)) left = true;
      if (rightBranch(r)) right = true;
    }

    // a bit more so the wheels are in the middle of the intersection
    delay_ms(PIVOT_CREEP_TIME);
    after = readLine();

    // still on the junction square (center + a side pair black)? then "straight" would be
    // read from the junction itself, not from the line past it. keep creeping until we're
    // past it (max JUNCTION_EXTRA_CREEP_MAX). does nothing when the line is already gone
    uint32_t extraStart = millis();
    while ((after & CENTER_MASK) && after != ALL_BLACK &&
           (leftBranch(after) || rightBranch(after)) &&
           millis() - extraStart < JUNCTION_EXTRA_CREEP_MAX) {

      if (link_stop_requested())
        return;

      after = readLine();
      if (leftBranch(after)) left = true;
      if (rightBranch(after)) right = true;
    }

    // still all black = circle, or we havent passed the cross line yet. keep creeping
    // and count: a circle stays (nearly) all black, a crossing line is gone by now.
    // (a single reading missed the end circle when the car came in at an angle
    // and one side of the bar was already out of the circle)
    if (after == ALL_BLACK) {
      int samples = 0, black = 0;
      uint32_t confirmStart = millis();
      while (millis() - confirmStart < END_CONFIRM_TIME) {
        uint8_t r = readLine();
        int n = 0;
        for (int i = 0; i < 5; i++) n += r >> i & 1;
        samples++;
        if (n >= 4) black++;
        after = r;
        delay_ms(2);
      }
      circle = samples > 0 && black * 10 >= samples * 7;   // 70% of readings
      if (circle) after = ALL_BLACK;
    }
  }

  if (creepStart != 0)
    creepMs = millis() - creepStart;     // before the brake, the brake isnt driving
  brakeCar();

  // not an intersection, the car just drifted. a real branch is extra black NEXT TO
  // the line, so the center sensor is still black when we see it. when the car
  // drifts, the line itself slides to the side and the center goes white. so:
  // center white when we saw it + line still off to that side after = drift.
  // (v1.17 only checked "after" and threw away real corners: past a corner the tape
  // is still under the side sensors)
  float afterErr = 0;
  bool lineAfter = !circle && lineError(after, &afterErr);
  bool centerWhite = !(first & CENTER_MASK) && !(again & CENTER_MASK);
  bool drifted = lineAfter && centerWhite &&
                 ((left && !right && afterErr <= -NODE_DRIFT_ERR) ||
                  (right && !left && afterErr >= NODE_DRIFT_ERR));
  (void)errBefore;
  if (drifted) {
    link_send("SKIP drift, not an intersection (sensors %c%c%c%c%c then %c%c%c%c%c)",
              '0' + (first & 1), '0' + (first >> 1 & 1), '0' + (first >> 2 & 1), '0' + (first >> 3 & 1), '0' + (first >> 4 & 1),
              '0' + (after & 1), '0' + (after >> 1 & 1), '0' + (after >> 2 & 1), '0' + (after >> 3 & 1), '0' + (after >> 4 & 1));
    readyForNode = false;              // wait for a centered line first
    lastNodeTime = millis();
    pidReset();
    segMs += creepMs;                  // we did drive that far, same segment
    lastDriveTick = millis();
    enter(ST_FOLLOW);
    return;
  }

  // past the cross line, black in the middle = line continues
  bool straight = !circle && (after & MIDDLE_MASK) != 0;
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

    maze_arrive(rel, circle, segMs);

    // once we found the end dont explore forever
    // (after a bad turn the map can think everything is new)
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

    if (circle) {                      // start/end circle: back out then turn around
      afterManeuver();
      enter(ST_EXIT_CIRCLE);
      return;
    }
  }

  afterManeuver();

  if (move == 'S') {
    enter(ST_FOLLOW);

  } else if (move == 'B') {
    // spin to the side with no branch, or skip one
    if (!right)     { turnDir = 1;  turnSkip = 0; }
    else if (!left) { turnDir = -1; turnSkip = 0; }
    else            { turnDir = 1;  turnSkip = 1; }
    uturnFromDeadEnd = false;
    enter(ST_UTURN);

  } else {
    turnDir = (move == 'R') ? 1 : -1;
    enter(ST_TURN);
  }
}


static void stTurn(void) {

  stateFirst = false;
  uint32_t elapsed = 0;

  bool ok = spinToLine(turnDir, 0, MAX_TURN_TIME, &elapsed);
  bool retried = false;
  if (!ok && !link_stop_requested()) {
    ok = retryTurn(turnDir, &elapsed);
    retried = true;
  }

  if (ok) {

    // how many 90s did we really spin? more than 1 = there was no line where we
    // wanted to go (fake branch, e.g. tape sticking out at a corner) and we stopped on
    // the next line round. tell the map, otherwise it thinks we're on the wrong line
    // only a clear 180 counts (2-3x a 90). turn times jump around when the motors are
    // weak, so anything else we trust the plan
    int quarters = 1;
    if (!retried && turnsLearned >= 2 && elapsed > avgTurn90 * 2 && elapsed < avgTurn90 * 3)
      quarters = 2;

    if (!retried && quarters == 1 && elapsed < avgTurn90 * 2) {
      // save how long a 90 deg turn takes (to tell corners from dead ends)
      // the first real turn replaces the guess straight away
      avgTurn90 = turnsLearned == 0 ? elapsed : (avgTurn90 * 3 + elapsed) / 4;
      turnsLearned++;
    } else if (quarters == 2 && mode == MODE_TRAIN) {
      link_send("TURN took %lu ms, a 90 is ~%lu ms", (unsigned long)elapsed, (unsigned long)avgTurn90);
      maze_turn_correct(turnDir > 0 ? quarters : 4 - quarters);
    }

    alignOnLine();
    afterManeuver();
    enter(ST_FOLLOW);
  } else if (!link_stop_requested()) {
    link_send("WARN turn failed");
    lastError = 0;
    enter(ST_RECOVER);
  }
}

static void stUturn(void) {

  stateFirst = false;
  uint32_t seg = segMs;                // distance to the dead end
  uint32_t elapsed = 0;

  bool ok = spinToLine(turnDir, turnSkip, UTURN_MAX_TIME, &elapsed);
  if (!ok && !link_stop_requested() && turnSkip == 0) {
    ok = retryTurn(turnDir, &elapsed);
    elapsed = avgTurn90 * 2;           // it did turn round, dont read it as a corner
  }

  if (!ok) {
    if (!link_stop_requested()) {
      link_send("WARN u-turn failed");
      lastError = 0;
      enter(ST_RECOVER);
    }
    return;
  }

  alignOnLine();
  afterManeuver();

  if (!uturnFromDeadEnd) {
    enter(ST_FOLLOW);
    return;
  }

  // short spin = we missed a corner and just turned into it
  bool corner = elapsed < avgTurn90 * CORNER_RATIO;
  char move = corner ? (turnDir > 0 ? 'R' : 'L') : 'B';

  if (mode == MODE_TRAIN) {

    if (corner) {
      maze_arrive(1 << (turnDir > 0 ? REL_R : REL_L), false, seg);
      maze_force_move(move);
    } else {
      maze_arrive(0, false, seg);      // dead end, only way is back
      if (maze_next_move() == 'D') {   // that was the last branch
        enter(ST_FINISHED);
        return;
      }
    }

  } else if (corner && solveStep < maze_best_len() && maze_best()[solveStep] == move) {
    // solving: missed corner but its the move we wanted anyway
    solveStep++;
    solveDriven = 0;
    link_send("STEP %d/%d %c", solveStep, maze_best_len(), move);
  } else {
    link_send("WARN unexpected %s while solving", corner ? "corner" : "dead end");
  }

  enter(ST_FOLLOW);
}

// back out of the circle onto the line and turn around
static void stExitCircle(void) {

  if (stateFirst) {
    stateFirst = false;
    backOnLine = false;
    phaseStart = millis();
    drive(-SCAN_SPEED, -SCAN_SPEED);
  }

  if (link_stop_requested())
    return;

  if (!backOnLine) {
    if (normalLine(readLine())) {
      backOnLine = true;
      phaseStart = millis();
    } else if (millis() - phaseStart > CIRCLE_REVERSE_TIMEOUT) {
      stopCar();
      link_send("WARN could not back out of the circle");
      enter(ST_RECOVER);
    }
    return;
  }

  if (millis() - phaseStart >= CIRCLE_REVERSE_EXTRA) {
    brakeCar();
    turnDir = 1;
    turnSkip = 0;
    uturnFromDeadEnd = false;
    enter(ST_UTURN);
  }
}

// recoverLine() from phase 0: small sweeps if we drifted, full spin otherwise
static void stRecover(void) {

  if (stateFirst) {
    stateFirst = false;
    searchStart = millis();
    centerStart = 0;
    waitingRetry = false;
    readyForNode = false;
    driftLoss = fabsf(lastError) >= DRIFT_ERR;
    link_send(driftLoss ? "LOST drifted off -> small sweeps" : "LOST -> full spin");
    stopCar();
  }

  // failed search, wait then try again
  if (waitingRetry) {
    stopCar();
    if (readLine() != 0) {
      lastNodeTime = millis();
      enter(ST_FOLLOW);
    } else if (millis() - failedAt > RETRY_AFTER) {
      waitingRetry = false;
      searchStart = millis();
    }
    return;
  }

  bool center = readLine() & CENTER_MASK;

  if (center) {

    if (centerStart == 0) {
      brakeCar();
      centerStart = millis();
    }
    stopCar();

    if (millis() - centerStart >= ALIGN_TIME) {
      // keep segMs, still the same segment
      searchTries = 0;
      readyForNode = false;
      lastNodeTime = millis();
      lineLostTime = 0;
      pidReset();
      alignOnLine();
      link_send("FOUND line");
      afterRecover = true;
      enter(ST_FOLLOW);
    }
    return;
  }

  centerStart = 0;

  int dir = lastTurnDirection;

  // drifted: sweep one side then the other
  if (driftLoss) {
    uint32_t t = millis() - searchStart;
    if (t >= 300 && t < 900)
      dir = -lastTurnDirection;
  }

  spin(dir, SEARCH_SPEED);

  // give up for now, retry later
  if (millis() - searchStart >= MAX_SEARCH_TIME) {

    stopCar();
    searchTries++;

    if (searchTries >= MAX_SEARCH_TRIES) {
      searchTries = 0;
      link_send("ERR line lost, stopping");
      enter(ST_IDLE);
      return;
    }

    link_send("WARN search failed, retry %d", searchTries);
    waitingRetry = true;
    failedAt = millis();
  }
}

static void stFinished(void) {

  stopCar();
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

// wiring tests (TEST_MODE in config.h)

static void sensorTest(void) {
  while (1) {
    uint8_t s = readLine();
    printf("L ");
    for (int i = 0; i < 5; i++)
      printf("%d ", (s >> i) & 1);
    printf("R\n");
    delay_ms(200);
  }
}

// v1.36: both wheels forward at rising PWM levels, to see which level gives a good speed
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

// task

void robot_task(void *arg) {

  motors_init();
  sensors_init();

  if (TEST_MODE == 1) sensorTest();
  if (TEST_MODE == 2) motorTest();
  if (TEST_MODE == 3) rampTest();

  if (maze_load())
    link_send("READY stored path %s", maze_best());
  else
    link_send("READY no stored path");

  while (1) {

    if (link_stop_requested()) {
      link_clear_stop();
      stopCar();
      enter(ST_IDLE);
      link_send("STOPPED");
    }

    handleCommands();

    switch (state) {
      case ST_IDLE:        stIdle();       break;
      case ST_LEAVE_START: stLeaveStart(); break;
      case ST_FOLLOW:      stFollow();     break;
      case ST_NODE:        stNode();       break;
      case ST_TURN:        stTurn();       break;
      case ST_UTURN:       stUturn();      break;
      case ST_EXIT_CIRCLE: stExitCircle(); break;
      case ST_RECOVER:     stRecover();    break;
      case ST_FINISHED:    stFinished();   break;
    }

    vTaskDelay(1);   // 1 ms so the idle task can run
  }
}
