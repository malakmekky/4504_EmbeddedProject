/*
ble_link.h
bluetooth to the pc app
service 7a1e0001-3c2b-4d8e-9f10-2b6c5d4e3f21
  CMD    7a1e0002-...  app writes TRAIN / SOLVE / STOP / PATH / STATUS / FORGET
  STATUS 7a1e0003-...  we notify text lines ending in '\n' (long ones come in pieces)
*/
#pragma once

#include <stdbool.h>

#define LINK_MSG_LEN 160

typedef enum {
  CMD_TRAIN,
  CMD_SOLVE,
  CMD_PATH,
  CMD_STATUS,
  CMD_FORGET,
} robot_cmd_t;

// start advertising + the send task (after nvs_flash_init)
void ble_link_init(void);

// get the next command if there is one (doesnt wait)
bool link_get_command(robot_cmd_t *cmd);

// STOP is a flag not a command so it can stop a turn right away
bool link_stop_requested(void);
void link_clear_stop(void);

// like printf, goes to serial + the app if it's connected
void link_send(const char *fmt, ...) __attribute__((format(printf, 1, 2)));

// same but waits if the queue is full (only for the map, not while driving)
void link_send_wait(const char *fmt, ...) __attribute__((format(printf, 1, 2)));
