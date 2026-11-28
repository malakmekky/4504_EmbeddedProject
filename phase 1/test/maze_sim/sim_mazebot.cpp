// sim_mazebot.cpp - runs the robot's own logic (main/mazebot.cpp, unchanged) on the maze from the
// photo / videos. The state machines, the map, loop closure, the X/Y check, depth-first exploration
// and Dijkstra are the real code; only the driving is simulated: at every junction the simulator
// tells the robot what its sensors would see and how far it drove (with optional mistakes).
// The robot's turns are completed by the simulator (a turn that hits a false branch is resolved
// the way the robot does it). Start = left circle, end = right circle (as in the photo).
// usage: ./run_mazebot.sh [runs] [dist_noise missed_branch ghost_branch missed_junction] [verbose_run]
#define private public
#include "mazebot_host.cpp"   // = main/mazebot.cpp, copied by run_mazebot.sh so host/arduino_shim.h is used
#undef private

#include <vector>

struct TN { int x, y; int nb[4]; };
static std::vector<TN> T;
static int startN, goalN;
static const int S = 30;                      // mm per unit of the photo coordinates (edges ~500-900 mm like the logs)

static int at(int x, int y) {
  for (size_t i = 0; i < T.size(); i++) if (T[i].x == x && T[i].y == y) return int(i);
  T.push_back({x, y, {-1, -1, -1, -1}});
  return int(T.size()) - 1;
}
static void edge(int a1, int d1, int a2, int d2) {          // photo coords: a across, d down the sheet
  int x1 = -a1 * S, y1 = d1 * S, x2 = -a2 * S, y2 = d2 * S;
  int a = at(x1, y1), b = at(x2, y2);
  int d = y2 > y1 ? 0 : x2 > x1 ? 1 : y2 < y1 ? 2 : 3;
  T[a].nb[d] = b; T[b].nb[(d + 2) % 4] = a;
}
static int tlen(int a, int d) { int b = T[a].nb[d]; return abs(T[a].x - T[b].x) + abs(T[a].y - T[b].y); }

static void buildMaze() {
  T.clear();
  startN = at(0, 0);
  edge(0, 0, 0, 20); edge(0, 20, 0, 40); edge(0, 40, 0, 60); edge(0, 60, 0, 85); edge(0, 85, 0, 110); edge(0, 110, 0, 130);
  edge(0, 20, 22, 20); edge(22, 20, 22, 40); edge(22, 40, 0, 40);
  edge(0, 85, 22, 85); edge(22, 85, 22, 110); edge(22, 110, 0, 110);
  edge(40, 14, 40, 20); edge(40, 20, 40, 60); edge(40, 60, 40, 130);
  edge(40, 20, 56, 20); edge(56, 20, 67, 20); edge(67, 20, 67, 8);
  edge(56, 20, 56, 60); edge(56, 60, 56, 90); edge(56, 90, 56, 130);
  edge(0, 60, 40, 60); edge(40, 60, 56, 60); edge(56, 60, 73, 60);
  edge(56, 90, 76, 90);
  edge(0, 130, 40, 130); edge(40, 130, 56, 130);
  goalN = at(-73 * S, 60 * S);
}

// the robot's own route cost: edge length + NODE_COST_MM per node
static long trueBest() {
  std::vector<long> dist(T.size(), 1L << 40); std::vector<bool> done(T.size(), false);
  dist[startN] = 0;
  for (;;) {
    int u = -1;
    for (size_t i = 0; i < T.size(); i++) if (!done[i] && (u < 0 || dist[i] < dist[u])) u = int(i);
    if (u < 0 || dist[u] >= (1L << 40)) break;
    done[u] = true;
    if (u != startN && (u == goalN)) continue;
    if (u != startN && (u == startN)) continue;
    for (int d = 0; d < 4; d++) { int v = T[u].nb[d]; if (v >= 0 && dist[u] + tlen(u, d) + NODE_COST_MM < dist[v]) dist[v] = dist[u] + tlen(u, d) + NODE_COST_MM; }
  }
  return dist[goalN];
}

static double rnd() { return double(rand()) / RAND_MAX; }

struct Result { bool ok; const char* why; int mapNodes; long cost, best; };

static Result runOnce(int seed, double DN, double MB, double GH, double MJ, bool verbose) {
  srand(seed);
  host_verbose = verbose;
  host_ms = 1000;
  Robot* R = new Robot();
  R->begin();
  R->nowMs_ = host_ms;
  R->startTraining(true);
  std::vector<int> trueOf(MAX_NODES, -1);
  trueOf[0] = startN;
  int tcur = startN;
  const char* why = "ok";

  for (int step = 0; step < 800; step++) {
    if (!R->missionActive()) break;
    if (R->motion_ == Robot::Motion::TURNING) {
      if (R->turnKind_ == Robot::TurnKind::RECOVER) { why = "a problem started a recovery search"; break; }
      if (R->turnKind_ == Robot::TurnKind::NODE && T[tcur].nb[R->turnTarget_] < 0) {
        // the exit the robot wants is not real: the spin finds the next real line (false branch)
        int found = 0;
        for (int k = R->turnQuarters_ + 1; k <= 3 && !found; k++) {
          int d = (int(R->turnStartHeading_) + R->turnDir_ * k + 8) % 4;
          if (T[tcur].nb[d] >= 0 && (R->maze_.node(R->cur_).exits >> d & 1)) found = k;
        }
        if (!found) { why = "turned toward an exit that does not exist"; break; }
        R->searching_ = true;
        R->resolveFalseBranch(found - LINE_LEAD_Q);
        if (!R->missionActive() || R->turnKind_ == Robot::TurnKind::RECOVER) { why = "false branch not resolved"; break; }
      }
      R->finishTurn();
      continue;
    }
    if (R->motion_ != Robot::Motion::FOLLOW_LINE && R->motion_ != Robot::Motion::LEAVE_START) break;

    int d = R->fromDir_;
    if (T[tcur].nb[d] < 0) { why = "map sent the car along a line that does not exist"; break; }
    double driven = 0;
    int th = d;
    for (;;) {                                 // drive, maybe over a junction without seeing it
      driven += tlen(tcur, th) * (1.0 + DN * (2 * rnd() - 1));
      tcur = T[tcur].nb[th];
      bool circ = tcur == startN || tcur == goalN;
      int sides = (T[tcur].nb[(th + 1) % 4] >= 0) + (T[tcur].nb[(th + 3) % 4] >= 0);
      if (!circ && T[tcur].nb[th] >= 0 && sides > 0 && rnd() < MJ) continue;
      break;
    }
    R->maze_.addDistance(float(driven));
    R->edgeMm_ += float(driven);
    host_ms += uint32_t(driven / 0.4);
    R->nowMs_ = host_ms;

    Observation o;
    bool circ = tcur == startN || tcur == goalN;
    int nl = T[tcur].nb[(th + 3) % 4], ns = T[tcur].nb[th], nr = T[tcur].nb[(th + 1) % 4];
    bool L = nl >= 0 && rnd() >= MB, Sx = ns >= 0, Rr = nr >= 0 && rnd() >= MB;
    if (nl < 0 && rnd() < GH) L = true;
    if (nr < 0 && rnd() < GH) Rr = true;
    if (circ) o = Robot::makeObs(false, false, false, true, false, Move::STRAIGHT);
    else if (!L && !Sx && !Rr) {
      // line ends -> turn-around spin (to the right): first real line = right exit (corner) or the line behind
      if (nr >= 0) o = Robot::makeObs(false, false, true, false, true, Move::RIGHT);
      else         o = Robot::makeObs(false, false, false, false, true, Move::BACK);
    } else o = Robot::makeObs(L, Sx, Rr, false, false, Move::STRAIGHT);
    R->onNodeArrival(o);
    if (R->cur_ < MAX_NODES) {
      if (trueOf[R->cur_] < 0) trueOf[R->cur_] = tcur;
      else if (trueOf[R->cur_] != tcur) { why = "the map merged two different junctions"; break; }
    }
    if (o.preTurned && o.preMove == Move::RIGHT) {}   // heading already handled by the robot
  }

  Result res{false, why, R->maze_.count(), 0, trueBest()};
  if (strcmp(why, "ok") == 0) {
    if (!R->maze_.complete()) res.why = R->maze_.finish() == NO_NODE ? "finish never found" : "exploration did not finish";
    else {
      long cost = 0; bool good = true;
      for (int i = 0; i + 1 < R->routeLen_; i++) {
        int a = trueOf[R->routeNode_[i]], b = trueOf[R->routeNode_[i + 1]], dd = -1;
        if (a < 0 || b < 0) { good = false; break; }
        for (int k = 0; k < 4; k++) if (T[a].nb[k] == b) dd = k;
        if (dd < 0) { good = false; break; }
        cost += tlen(a, dd) + NODE_COST_MM;
      }
      res.cost = cost;
      if (!good) res.why = "route goes through places that are not connected";
      else if (cost != res.best) res.why = "route is not the shortest";
      else { res.ok = true; res.why = "SHORTEST PATH"; }
    }
  }
  delete R;
  return res;
}

int main(int argc, char** argv) {
  int runs = argc > 1 ? atoi(argv[1]) : 10;
  double DN = argc > 2 ? atof(argv[2]) : 0, MB = argc > 3 ? atof(argv[3]) : 0;
  double GH = argc > 4 ? atof(argv[4]) : 0, MJ = argc > 5 ? atof(argv[5]) : 0;
  int vrun = argc > 6 ? atoi(argv[6]) : 0;
  buildMaze();
  printf("photo maze (%zu junctions), %d runs, distance error %.0f%%, missed side branch %.0f%%, fake branch %.0f%%, drove over junction %.0f%%\n",
         T.size(), runs, DN * 100, MB * 100, GH * 100, MJ * 100);
  int ok = 0;
  for (int r = 1; r <= runs; r++) {
    Result x = runOnce(r * 7919 + 1, DN, MB, GH, MJ, r == vrun);
    if (x.ok) ok++;
    printf("  run %2d: %-46s map %2d nodes   route cost %ld (best %ld)\n", r, x.why, x.mapNodes, x.cost, x.best);
  }
  printf("  SHORTEST PATH %d/%d\n", ok, runs);
  return 0;
}
