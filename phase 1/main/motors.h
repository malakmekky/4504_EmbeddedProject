/*
motors.h
L298N motor driver
*/
#pragma once

void motors_init(void);

// -255..255, negative = backwards
void drive(int left, int right);

// pwm off, wheels just roll
void stopCar(void);

// brake for BRAKE_TIME so it stops quicker
void brakeCar(void);

// spin in place, 1 = right, -1 = left
void spin(int dir, int speed);
