// demo_maze1.c - runs the REAL main/maze.c (map, DFS exploring, Dijkstra, solve steps) on a
// simulated car driving the maze drawn in Maze_1.pdf, and writes every message the car would
// send, in the same format, plus the true position of the car. SIMULATION, no robot involved.
// build: cc -std=c11 -w -Istub -I../main demo_maze1.c ../main/maze.c -o demo_maze1
// usage: ./demo_maze1 [noise]    noise = +- error of every measured driving time, default 0 (exact times)
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>
#include "maze.h"

void link_send(const char *f, ...) { printf("LOG "); va_list a; va_start(a,f); vprintf(f,a); va_end(a); printf("\n"); }
void link_send_wait(const char *f, ...) { printf("LOG "); va_list a; va_start(a,f); vprintf(f,a); va_end(a); printf("\n"); }

// the drawing, in pixels of the 1500 x 2000 render of Maze_1.pdf (page x right, page y down)
typedef struct { int px, py; const char *name; } pnode;
static pnode P[] = {
  {150,150,"START"},   //0
  {150,700,"B"},       //1
  {570,700,"C"},       //2
  {900,700,"D"},       //3
  {1350,700,"E"},      //4
  {1350,150,"F"},      //5
  {900,150,"T"},       //6
  {570,150,"G"},       //7
  {570,1000,"H"},      //8
  {150,1000,"I"},      //9
  {150,1600,"J"},      //10 dead end
  {570,1430,"K"},      //11
  {900,1430,"L"},      //12
  {1125,1430,"M"},     //13
  {1125,1085,"N"},     //14 dead end
  {1350,1430,"O"},     //15 dead end
  {570,1850,"Pc"},     //16
  {150,1850,"Q"},      //17 dead end
  {900,1850,"R"},      //18
  {1350,1850,"END"},   //19
};
#define NP ((int)(sizeof(P)/sizeof(P[0])))
static const int E[][2] = {
  {0,1},{1,2},{2,3},{3,4},{4,5},{5,6},{6,7},{7,2},{6,3},{2,8},{8,9},{9,10},{8,11},{11,12},
  {12,13},{13,14},{13,15},{11,16},{16,17},{12,18},{18,19},{3,12}
};
#define NE ((int)(sizeof(E)/sizeof(E[0])))
#define MS_PER_PX 3

// map frame of maze.c: x east, y north, car leaves the start going north (= down the page)
static int mx(int i) { return -(P[i].px - P[0].px); }
static int my(int i) { return  (P[i].py - P[0].py); }
static int nb[NP][4];     // neighbour by N E S W
static int startN = 0, goalN = 19;

static void build(void) {
  for (int i = 0; i < NP; i++) for (int d = 0; d < 4; d++) nb[i][d] = -1;
  for (int e = 0; e < NE; e++) {
    int a = E[e][0], b = E[e][1], d;
    int dx = mx(b) - mx(a), dy = my(b) - my(a);
    d = dy > 0 ? 0 : dy < 0 ? 2 : dx > 0 ? 1 : 3;
    nb[a][d] = b; nb[b][(d + 2) % 4] = a;
  }
}
static int deg(int i) { int c = 0; for (int d = 0; d < 4; d++) c += nb[i][d] >= 0; return c; }
static int len(int a, int d) { int b = nb[a][d]; return (abs(mx(a) - mx(b)) + abs(my(a) - my(b))) * MS_PER_PX; }
static double noise = 0.0;
static uint32_t measured(int a, int d) {
  double r = 1.0 + noise * (2.0 * rand() / RAND_MAX - 1.0);
  return (uint32_t)(len(a, d) * r);
}
static int relOf(char m) { return strchr("SRBL", m) - "SRBL"; }

int main(int argc, char **argv) {
  if (argc > 1) noise = atof(argv[1]);
  srand(7);
  build();

  for (int i = 0; i < NP; i++) printf("TRUE %d %d %d %s\n", i, P[i].px, P[i].py, P[i].name);
  for (int e = 0; e < NE; e++) printf("TRUEEDGE %d %d\n", E[e][0], E[e][1]);
  printf("PHASE TRAIN\n");
  maze_reset();
  int cur = startN, h = 0, moves = 0;
  printf("ARRIVE %d\n", cur);
  while (moves++ < 400) {
    int prev = cur;
    uint32_t seg = measured(cur, h);
    cur = nb[cur][h];
    printf("DRIVE %d %d\n", prev, cur);
    printf("ARRIVE %d\n", cur);
    int back = (h + 2) % 4;
    bool circle = (cur == startN || cur == goalN);
    char m;
    if (!circle && deg(cur) == 1) {                     // dead end: sweep, then u-turn
      maze_arrive(0, false, seg);
      m = maze_next_move();
    } else {
      uint8_t rel = 0;
      if (!circle) for (int d = 0; d < 4; d++) if (d != back && nb[cur][d] >= 0) rel |= 1 << ((d - h + 4) % 4);
      maze_arrive(rel, circle, seg);
      m = maze_next_move();
    }
    if (m == 'D') break;
    h = (h + relOf(m)) % 4;
    if (nb[cur][h] < 0) { printf("ERROR map says %c at %s but there is no line\n", m, P[cur].name); return 1; }
  }
  if (!maze_goal_found() || !maze_compute_best()) { printf("ERROR training failed\n"); return 1; }
  if (maze_explored()) printf("LOG MAZE EXPLORED - every branch mapped, car is at the end circle\n");
  printf("LOG PATH RAW %s\n", maze_raw());
  printf("LOG PATH BEST %s\n", maze_best());
  maze_send_map();
  printf("LOG TRAIN_DONE best=%d moves\n", maze_best_len());

  printf("PHASE SOLVE\n");
  const char *best = maze_best();
  int step = 0; uint32_t driven = 0;
  cur = startN; h = 0;
  printf("ARRIVE %d\n", cur);
  for (int guard = 0; guard < 200; guard++) {
    int prev = cur;
    uint32_t seg = measured(cur, h);
    driven += seg;
    cur = nb[cur][h];
    printf("DRIVE %d %d\n", prev, cur);
    printf("ARRIVE %d\n", cur);
    if (cur == goalN) break;
    int back = (h + 2) % 4;
    bool l = false, s = false, r = false;
    for (int d = 0; d < 4; d++) {
      if (d == back || nb[cur][d] < 0) continue;
      int rel = (d - h + 4) % 4;
      if (rel == 0) s = true; else if (rel == 1) r = true; else if (rel == 3) l = true;
    }
    if (deg(cur) == 1) { printf("ERROR solve reached a dead end at %s\n", P[cur].name); return 1; }
    if (deg(cur) == 2 && s) continue;                  // a straight line, no junction
    uint32_t before = driven;
    char m = maze_solve_move(&step, l, s, r, driven);
    (void)before;
    if (m == 'S') { /* keep distance running if the move was ignored */ }
    driven = 0;
    h = (h + relOf(m)) % 4;
    if (nb[cur][h] < 0) { printf("ERROR solve turned into nothing at %s\n", P[cur].name); return 1; }
  }
  printf("LOG SOLVE_DONE steps=%d/%d\n", step, maze_best_len());
  printf("PHASE DONE\n");
  return cur == goalN ? 0 : 1;
}
