/*
config.h
phase 1 - embedded
 */
#pragma once

#include "driver/gpio.h"

// ---------------- pins ----------------

// H bridge 
#define PIN_ENA GPIO_NUM_21
#define PIN_IN1 GPIO_NUM_19
#define PIN_IN2 GPIO_NUM_18
#define PIN_IN3 GPIO_NUM_22
#define PIN_IN4 GPIO_NUM_23
#define PIN_ENB GPIO_NUM_4

//sensors
#define PIN_SENSOR_1 GPIO_NUM_25   
#define PIN_SENSOR_2 GPIO_NUM_33
#define PIN_SENSOR_3 GPIO_NUM_32   
#define PIN_SENSOR_4 GPIO_NUM_35
#define PIN_SENSOR_5 GPIO_NUM_34   

#define PWM_FREQ_HZ 1000           //given PWM

// ---------------- speeds (255 = max) ----------------
#define NORMAL_SPEED       110   // v1.37: back to the 26 Nov GitHub value (v1.32-v1.35 used 70-90, too slow)
#define TURN_SPEED         120     
#define SCAN_SPEED          90   // v1.37: GitHub 26 Nov value
#define KICK_SPEED         160     
#define FOLLOW_MAX_SPEED   150   // v1.37: GitHub 26 Nov value
#define SEARCH_SPEED       100   // v1.37: GitHub 26 Nov value
#define SOLVE_SPEED_BOOST    0    
// ---------------- timings (ms) ----------------
#define KICK_TIME           40     
#define PIVOT_CREEP_TIME    50     
#define BRAKE_TIME          30     
#define NODE_TIME          130    
#define NODE_CONFIRM_TIME   15     
#define MIN_TURN_TIME      180     
#define MAX_TURN_TIME     2200     
#define TURN_STABLE_TIME    30     // center must stay on the line this long
#define COOLDOWN_TIME      200     // min time between 2 intersections (was 300)
#define LOST_TIME          120     
#define TURN_PROTECTION_TIME 350   
#define ALIGN_TIME          30     
#define MAX_SEARCH_TIME   6000     
#define RETRY_AFTER       1500     
#define MAX_SEARCH_TRIES     3     // give up after 3 failed searches

#define END_CONFIRM_TIME   120     // extra creep to confirm the end circle (70% of readings need 4-5 black)
#define CIRCLE_DRIVE_TIME  150     // driving over all black this long = a circle, even if node checks are paused
#define NODE_DRIFT_ERR     1.5f    // line still this far to the side after a "branch" = just drift, not a node
#define JUNCTION_EXTRA_CREEP_MAX 100  // keep creeping this long if the bar is still on the junction (0 = off)
#define START_TIMEOUT     6000   // v1.35 (was 3000) the slow car did not reach the line in 3 s
#define START_KICK_TIME      0     // forward kick at KICK_SPEED when a run starts (v1.27, off in v1.31: made the car jump off the line)
#define FOLLOW_KICK          0     // 1 = kick when FOLLOW starts (v1.28, off in v1.31: it threw the car off the line after RECOVER)
#define PLAN_MAX_TRIES       3     // v1.31: give up on a node after planning a route to it this many times in a row
#define START_DELAY       1000     // pause after TRAIN/SOLVE is received
#define TRAIN_MAX_TIME  180000     // after finding the end, stop exploring after this and use the map we have
#define UTURN_MAX_TIME    4000     // max time for a 180
#define TURN90_GUESS_MS    500     
#define CORNER_RATIO       1.5f    
#define LINE_GAP_MS         15     // center has to see white this long between 2 lines when spinning
#define CIRCLE_REVERSE_EXTRA 250   
#define CIRCLE_REVERSE_TIMEOUT 2500

// ---------------- maze map ----------------
#define MATCH_TOL_FRAC     0.35f   // new edge ends at a node we know if it's within 35% of the length (0.35 was best in the sim)
#define MATCH_TOL_MIN       200    // or 200 ms if that's bigger (was 250)
#define MATCH_TOL_MAX       600    // and never more than this
#define MATCH_TOL_EDGE_FRAC 0.6f   // or more than this x the shortest line we measured (dense tracks)
#define CIRCLE_TOL_FRAC    0.30f   // before we find the end, a circle this close to the start = the start
#define CIRCLE_TOL_MIN      400    // at least 400 ms
#define CIRCLE_TOL_MAX     1000    // at most 1000 ms so the end isnt mistaken for the start

// line following ---------------------------
#define DRIFT_ERR          0.9f    // error bigger than this when we lose the line = drifted off
#define KP                35.0f    // v1.37: GitHub 26 Nov value, tuned together with the speeds above
#define KI                 0.0f   
#define KD                 0.0f    // wobble
#define PID_PERIOD_MS        5    
#define INTEGRAL_LIMIT     2.0f

// bluetooth enable
#define BLE_DEVICE_NAME "LineBot"


// align in place after turns / recover (v1.32, from the team 5 car)
#define ALIGN_ON             1
#define ALIGN_SPEED         80
#define ALIGN_STABLE_TIME   70     // line must stay centered this long
#define ALIGN_TIMEOUT     1500     // give up aligning after this and just follow

#define TRAIN_LEFT_FIRST     0     // v1.37: 0 = try right exits first (default), 1 = try left exits first. same full exploration either way


// ---------------- v1.38 "zvey drive" (driving of the working zvey_code.ino car) ----------------
#define ZV_BASE_SPEED       90     // zvey car: 75. our car was weak at 70-90, raise/lower after the ramp test
#define ZV_TURN_SPEED      160     // tank turn / sweep speed (one wheel forward, one backward) - zvey: 160
#define ZV_BOOST_SPEED     150     // kick from standing still - zvey: 150
#define ZV_BOOST_TIME       40     // ms - zvey: 40
#define ZV_KP             20.0f    // zvey: 20 (error is -4..4)
#define ZV_KD             35.0f    // zvey: 35, on the change of the error
#define ZV_TURN_BLIND      250     // ms of spinning before the center sensor is looked at (90 deg turn) - zvey: 250
#define ZV_UTURN_BLIND     300     // same for a u-turn - zvey: 300
#define ZV_TURN_TIMEOUT   4000     // a turn that never finds the line gives up - zvey: 4000
#define ZV_TURN_LOCKOUT    300     // no junction check this long after a turn - zvey: 300
#define ZV_REVERSE_TIME    450     // backing out of the end/start circle - zvey: 450
#define ZV_DEAD_END_SWEEP  450     // sweep before it is a dead end - zvey: 450
#define ZV_DRIFT_SWEEP    1500     // sweep when the line slid off the side (|error| >= 3)
#define ZV_LOST_TIME         0     // ms without any black before the sweep starts

#define TEST_MODE 0   // 0 = normal, 2 = wheel test, 3 = speed ramp test (both wheels, PWM 70..220), 4 = tank-turn test (spin right/left)
