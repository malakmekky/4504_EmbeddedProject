// the maze from the photo (28 Nov), run through main/maze.c with sim2.c's driving model.
// coordinates: a = across the sheet (left -> right in the photo), d = down the sheet from the
// left circle, x10. the car leaves the start going down the sheet = north in the sim.
// sim x = -a, sim y = d (a rotation, so left / right turns stay the same as on the real track)
// assumed (cut off in the photo): the right long line ends at the bottom line (corner),
// the short right branch is a dead end
// usage: ./run_photo.sh [runs] [dist_noise missed_junction missed_branch ghost_branch]
#define main sim2_main
#include "sim2.c"
#undef main

#define E(a1, d1, a2, d2) edge(-(a1), (d1), -(a2), (d2))

static void mazePhoto(void) {
  TN = 0; UNIT = 25;
  startN = at(0, 0);
  // left line: start circle down to the bottom
  E(0, 0, 0, 20); E(0, 20, 0, 40); E(0, 40, 0, 60); E(0, 60, 0, 85); E(0, 85, 0, 110); E(0, 110, 0, 130);
  // top square on the left line
  E(0, 20, 22, 20); E(22, 20, 22, 40); E(22, 40, 0, 40);
  // lower square on the left line
  E(0, 85, 22, 85); E(22, 85, 22, 110); E(22, 110, 0, 110);
  // middle line: short dead end at the top, then down to the bottom
  E(40, 14, 40, 20); E(40, 20, 40, 60); E(40, 60, 40, 130);
  // top cross line from the middle line to the hook, hook goes up to a dead end
  E(40, 20, 56, 20); E(56, 20, 67, 20); E(67, 20, 67, 8);
  // right line from the top cross line down to the bottom
  E(56, 20, 56, 60); E(56, 60, 56, 90); E(56, 90, 56, 130);
  // long cross line: left line -> middle -> right -> end circle
  E(0, 60, 40, 60); E(40, 60, 56, 60); E(56, 60, 73, 60);
  // short branch to the right (dead end)
  E(56, 90, 76, 90);
  // bottom line
  E(0, 130, 40, 130); E(40, 130, 56, 130);
  goalN = at(-73, 60);
}

int main(int argc, char **argv) {
  int runs = argc > 1 ? atoi(argv[1]) : 10;
  if (argc > 2) { DIST_NOISE = atof(argv[2]); MISS_JUNCTION = atof(argv[3]); MISS_BRANCH = atof(argv[4]); GHOST = atof(argv[5]); }
  printf("photo maze, %d runs, noise: dist %.2f, missed junction %.2f, missed branch %.2f, ghost branch %.2f\n",
         runs, DIST_NOISE, MISS_JUNCTION, MISS_BRANCH, GHOST);
  int ok = 0;
  for (int r = 1; r <= runs; r++) {
    mazePhoto();
    int want = trueShortest();
    srand(r * 7919 + 3);
    verbose = getenv("VRUN") && atoi(getenv("VRUN")) == r;
    int moves = train();
    const char *why = "";
    int d = 0;
    if (!moves) why = "training broke";
    else if (!maze_goal_found()) why = "never found the end";
    else if (!maze_compute_best()) why = "no route in the map";
    else {
      d = solve();
      if (d == want) { ok++; why = "SHORTEST PATH"; }
      else if (d) why = "reached the end, not the shortest";
      else why = "solve got lost";
    }
    printf("  run %2d: %-34s best path %-10s length %d (shortest %d)\n",
           r, why, maze_best_len() ? maze_best() : "-", d, want);
  }
  printf("  SHORTEST PATH %d/%d\n", ok, runs);
  return 0;
}
