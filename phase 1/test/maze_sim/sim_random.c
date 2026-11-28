// random mazes for the simulator: every map is generated new (grid maze with dead ends
// from a random DFS + a few extra lines that make loops). start circle under the bottom
// left cell, end circle on top of a random top-row cell.
// uses sim2.c for training / solving with the same sensor mistakes.
// usage: ./run_random.sh [maps] [dist_noise missed_junction missed_branch ghost_branch]
#define main sim2_main
#include "sim2.c"
#undef main

static int GW, GH;
static bool linked[8][8][4];          // grid cell links, dir N E S W

static void carve(int x, int y, bool seen[8][8]) {
  seen[x][y] = true;
  int order[4] = {0, 1, 2, 3};
  for (int i = 3; i > 0; i--) { int j = rand() % (i + 1); int t = order[i]; order[i] = order[j]; order[j] = t; }
  static const int DX[4] = {0, 1, 0, -1}, DY[4] = {1, 0, -1, 0};
  for (int k = 0; k < 4; k++) {
    int d = order[k], nx = x + DX[d], ny = y + DY[d];
    if (nx < 0 || ny < 0 || nx >= GW || ny >= GH || seen[nx][ny]) continue;
    linked[x][y][d] = linked[nx][ny][(d + 2) % 4] = true;
    carve(nx, ny, seen);
  }
}

static void mazeRandom(int seed) {
  srand(seed * 104729 + 17);
  GW = 3 + rand() % 3;                  // 3..5 cells wide
  GH = 3 + rand() % 3;                  // 3..5 cells high
  memset(linked, 0, sizeof linked);
  bool seen[8][8] = {{0}};
  carve(0, 0, seen);

  // extra lines = loops
  int loops = 1 + rand() % 4;
  for (int k = 0, tries = 0; k < loops && tries < 100; tries++) {
    int x = rand() % GW, y = rand() % GH, d = rand() % 2;   // N or E
    int nx = x + (d == 1), ny = y + (d == 0);
    if (nx >= GW || ny >= GH || linked[x][y][d]) continue;
    linked[x][y][d] = linked[nx][ny][d + 2] = true;
    k++;
  }

  TN = 0;
  UNIT = 200 + rand() % 120;            // line length per grid step (ms)
  startN = at(0, -1);
  edge(0, -1, 0, 0);
  for (int x = 0; x < GW; x++)
    for (int y = 0; y < GH; y++) {
      if (linked[x][y][1]) edge(x * 2, y * 2, x * 2 + 2, y * 2);
      if (linked[x][y][0]) edge(x * 2, y * 2, x * 2, y * 2 + 2);
    }
  int gx = (GW / 2) + rand() % (GW - GW / 2);   // right half of the top row
  edge(gx * 2, (GH - 1) * 2, gx * 2, (GH - 1) * 2 + 1);
  goalN = at(gx * 2, (GH - 1) * 2 + 1);
}

int main(int argc, char **argv) {
  int maps = argc > 1 ? atoi(argv[1]) : 80;
  if (argc > 2) { DIST_NOISE = atof(argv[2]); MISS_JUNCTION = atof(argv[3]); MISS_BRANCH = atof(argv[4]); GHOST = atof(argv[5]); }
  printf("%d random maps, noise: dist %.2f, missed junction %.2f, missed branch %.2f, ghost branch %.2f\n",
         maps, DIST_NOISE, MISS_JUNCTION, MISS_BRANCH, GHOST);
  int ok = 0, reached = 0, trained = 0, found = 0;
  for (int i = 1; i <= maps; i++) {
    mazeRandom(i);
    int want = trueShortest();
    srand(i * 7919);
    if (!train()) continue;
    trained++;
    if (!maze_goal_found() || !maze_compute_best()) continue;
    found++;
    int d = solve();
    if (d) reached++;
    if (d == want) ok++;
  }
  printf("  training finished %d/%d, end found %d/%d, solve reached end %d/%d\n", trained, maps, found, maps, reached, maps);
  printf("  SHORTEST PATH %d/%d = %.0f%%\n", ok, maps, 100.0 * ok / maps);
  return 0;
}
