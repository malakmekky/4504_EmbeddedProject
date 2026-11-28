/*
config.h
phase 1 - embedded
all pins and tuning values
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

// sensors, 1 = leftmost
#define PIN_SENSOR_1 GPIO_NUM_25
#define PIN_SENSOR_2 GPIO_NUM_33
#define PIN_SENSOR_3 GPIO_NUM_32
#define PIN_SENSOR_4 GPIO_NUM_35
#define PIN_SENSOR_5 GPIO_NUM_34

#define PWM_FREQ_HZ 1000

// ---------------- driving (PWM, 255 = max) ----------------
#define BASE_SPEED          90     // line following
#define SCAN_SPEED          70     // creeping over a junction
#define SPIN_SPEED         110     // tank turns and sweeps (one wheel forward, one backward)
#define BOOST_SPEED        140     // kick when the wheels start from standing still
#define BOOST_TIME          40
#define SOLVE_SPEED_BOOST    0     // extra speed when solving

// line following (PD on an error of -4..4)
#define LINE_KP           20.0f
#define LINE_KD           35.0f

// ---------------- turns and lost line (ms) ----------------
#define TURN_BLIND_TIME    250     // spin this long before looking for the new line
#define UTURN_BLIND_TIME   300
#define TURN_TIMEOUT      4000     // give up a turn that never finds the line
#define TURN_LOCKOUT       150     // no junction check this long after a turn
#define REVERSE_TIME       450     // backing out of a circle
#define DEAD_END_SWEEP     450     // sweep this long before calling it a dead end
#define DRIFT_SWEEP       1500     // sweep when the line slid off the side
#define LOST_SWEEP_DELAY     0     // no black this long before the sweep starts
#define BRAKE_TIME          30

// ---------------- junctions and circles (ms) ----------------
#define NODE_CONFIRM_TIME   15     // second reading to make sure it is a junction
#define NODE_TIME          130     // creep while collecting left / right branches
#define PIVOT_CREEP_TIME    50     // a bit more so the wheels are on the junction
#define JUNCTION_EXTRA_CREEP_MAX 100  // keep creeping while still on the junction square
#define COOLDOWN_TIME      150     // min time between 2 junctions
#define END_CONFIRM_TIME   120     // circle = 70% of readings in this time have 4+ black
#define CIRCLE_DRIVE_TIME  150     // all black this long while driving = a circle

// ---------------- runs ----------------
#define START_DELAY       1000     // pause after TRAIN / SOLVE
#define START_TIMEOUT     6000     // max time to find the line leaving the start
#define TRAIN_MAX_TIME  180000     // once the end is found, stop exploring after this
#define PLAN_MAX_TRIES       3     // give up on a node after planning to it this many times
#define TRAIN_LEFT_FIRST     0     // 0 = right exits first, 1 = left exits first

// ---------------- maze map ----------------
#define MATCH_TOL_FRAC     0.25f   // a new line ends at a known node if within 25% of its length
#define MATCH_TOL_MIN       200    // at least this (ms)
#define MATCH_TOL_MAX       600    // at most this
#define MATCH_TOL_EDGE_FRAC 0.6f   // and at most this x the shortest line measured
#define MATCH_SIDE_TOL      300    // sideways error allowed: a parallel line this close is the same line
#define CIRCLE_TOL_FRAC    0.30f   // a circle this close to the start is the start
#define CIRCLE_TOL_MIN      400
#define CIRCLE_TOL_MAX     1000

#define BLE_DEVICE_NAME "LineBot"

//#define TEST_MODE 0   // 0 normal, 1 sensors, 2 each wheel, 3 speed ramp, 4 tank turn
