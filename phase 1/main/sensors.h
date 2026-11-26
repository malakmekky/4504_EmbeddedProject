/*
sensors.h
5 IR sensors (HW-871), reading is 5 bits, bit 0 = leftmost, 1 = black
*/
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define ALL_BLACK   0b11111
#define CENTER_MASK 0b00100
#define MIDDLE_MASK 0b01110

void sensors_init(void);

uint8_t readLine(void);

// 2 left sensors on black
bool leftBranch(uint8_t s);

// 2 right sensors on black
bool rightBranch(uint8_t s);

// line is under the middle (normal following)
bool normalLine(uint8_t s);

// where the line is, -2 (left) to +2 (right)
// false if nothing is black
bool lineError(uint8_t s, float *error);
