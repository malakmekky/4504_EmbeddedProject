/*
maze.h
every intersection / corner / dead end / circle is a node with:
  - x, y (from the heading and how long we drove, no encoders)
  - exits N/E/S/W (true if theres a line that way)
  - which node each exit goes to + the length (-1 = not explored yet)
the car starts facing N, every 90 deg turn changes the heading by one (N E S W)
exploring: take an unexplored exit if there is one, if not drive to the closest
node that still has one. done when nothing is left, then dijkstra for start -> end
*/
#pragma once

#include <stdbool.h>
#include <stdint.h>

#define MAZE_MAX_NODES 64
#define MAZE_MAX_MOVES 128

// directions relative to the car = number of 90 deg turns clockwise
#define REL_S 0   // straight
#define REL_R 1   // right
#define REL_B 2   // back
#define REL_L 3   // left

// new map, start at (0,0) facing north
void maze_reset(void);

// car got to a node
//   relExits : branches we saw (1 << REL_x), back gets added anyway
//   circle   : start/end circle (all black)
//   segMs    : time driven since the last node
void maze_arrive(uint8_t relExits, bool circle, uint32_t segMs);

// where to go next from here, also updates the heading
// 'S' 'R' 'L' 'B', or 'D' when everything is explored
char maze_next_move(void);

// car already turned this way (overshot a corner), just fix the map
void maze_force_move(char move);

// the turn ended on a different line than planned (that branch wasnt real)
// rel = where the car really ended up, relative to how it got to the node (REL_x)
void maze_turn_correct(int rel);

// solving: pick the move at a junction. step = where we are in the path (gets updated),
// driven = ms driven since the last step
char maze_solve_move(int *step, bool left, bool straight, bool right, uint32_t driven);

bool maze_goal_found(void);

// true when every branch is mapped (and the car is back at the end circle)
bool maze_explored(void);

// dijkstra start -> end, gives the moves for solving
bool maze_compute_best(void);

const char *maze_best(void);
int maze_best_len(void);
const char *maze_raw(void);     // all the moves while exploring

// send the map to the pc (MAP lines)
void maze_send_map(void);

// save the path in flash so it's still there after a reset
bool maze_save(void);
bool maze_load(void);

// delete the saved path + map (new maze / starting from the other circle)
void maze_forget(void);
