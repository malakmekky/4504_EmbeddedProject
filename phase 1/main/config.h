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
#define NORMAL_SPEED       110     
#define TURN_SPEED         120     
#define SCAN_SPEED          90     
#define KICK_SPEED         160     
#define FOLLOW_MAX_SPEED   150     
#define SEARCH_SPEED       100     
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
#define START_TIMEOUT     3000     // max time to drive out of the start circle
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
#define KP                35.0f    // stronger steering, at 25 it drifted off on almost every line (was 25)
#define KI                 0.0f   
#define KD                 0.0f    // wobble
#define PID_PERIOD_MS        5    
#define INTEGRAL_LIMIT     2.0f

// bluetooth enable
#define BLE_DEVICE_NAME "LineBot"


#define TEST_MODE 0
