/*
maze.c
the map (graph), exploring it (dfs) and the shortest path (dijkstra)
*/
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "nvs_flash.h"
#include "nvs.h"

#include "config.h"
#include "ble_link.h"
#include "maze.h"

typedef struct {
  int32_t x, y;
  uint8_t exits;            // bit d = line in direction d (N E S W)
  bool circle;              // start or end circle
  int16_t nbr[4];           // node through exit d, -1 = not explored
  uint8_t skip;             // exits we gave up on (could not get there), v1.31
  uint32_t len[4];          // edge length in ms
} node_t;

static node_t nodes[MAZE_MAX_NODES];
static int nodeCount = 0;
static int curNode = 0;
static int goalNode = -1;
static int heading = 0;               // where the car is facing, 0 = N
static bool exploreDone = false;
static int lastPlanTarget = -1;       // node we last planned a route to
static int planRepeat = 0;            // how many times in a row we planned to it (v1.31)

// route to the nearest unexplored branch, routePos = where we are on it
static int16_t route[MAZE_MAX_NODES];
static int routeLen = 0;
static int routePos = 0;

static const char *arriveHow = "";    // printed with the decision
static uint32_t driftMs = 0;          // how far we drove since we were last sure where we are

static char rawPath[MAZE_MAX_MOVES + 1];
static int rawLen = 0;
static char bestPath[MAZE_MAX_MOVES + 1];
static int bestLen = 0;
static int16_t bestNodes[MAZE_MAX_NODES];
static int bestNodeCount = 0;
static uint32_t bestDist[MAZE_MAX_MOVES + 1];   // expected driving (ms) before each move, last = to the end
static int arriveHeading = 0;                   // heading when we got to curNode (before turning)

static const int DX[4] = { 0, 1, 0, -1 };
static const int DY[4] = { 1, 0, -1, 0 };
static const char DIR_CH[] = "NESW";
static const char REL_CH[] = "SRBL";

#define NO_DIST 0xFFFFFFFFu

// helpers

static int opposite(int d) {
  return (d + 2) % 4;
}

static int newNode(int32_t x, int32_t y, uint8_t exits, bool circle) {

  if (nodeCount >= MAZE_MAX_NODES)
    return -1;

  node_t *n = &nodes[nodeCount];
  n->x = x;
  n->y = y;
  n->exits = exits;
  n->circle = circle;
  n->skip = 0;
  for (int d = 0; d < 4; d++) {
    n->nbr[d] = -1;
    n->len[d] = 0;
  }
  return nodeCount++;
}

static void connect(int a, int d, int b, uint32_t len) {
  nodes[a].nbr[d] = b;
  nodes[a].len[d] = len;
  nodes[a].exits |= 1 << d;
  nodes[b].nbr[opposite(d)] = a;
  nodes[b].len[opposite(d)] = len;
  nodes[b].exits |= 1 << opposite(d);
}

static bool hasUnexplored(int i) {
  for (int d = 0; d < 4; d++)
    if ((nodes[i].exits >> d & 1) && !(nodes[i].skip >> d & 1) && nodes[i].nbr[d] < 0)
      return true;
  return false;
}

static int dirTo(int a, int b) {
  for (int d = 0; d < 4; d++)
    if (nodes[a].nbr[d] == b)
      return d;
  return -1;
}

static void exitsStr(uint8_t e, char *out) {
  int k = 0;
  for (int d = 0; d < 4; d++)
    if (e >> d & 1)
      out[k++] = DIR_CH[d];
  if (k == 0)
    out[k++] = '-';
  out[k] = '\0';
}

// shortest distance from src to every node
static void dijkstra(int src, uint32_t *dist, int16_t *prev) {

  bool done[MAZE_MAX_NODES] = { 0 };

  for (int i = 0; i < nodeCount; i++) {
    dist[i] = NO_DIST;
    prev[i] = -1;
  }
  dist[src] = 0;

  while (1) {

    int u = -1;
    for (int i = 0; i < nodeCount; i++)
      if (!done[i] && dist[i] != NO_DIST && (u < 0 || dist[i] < dist[u]))
        u = i;

    if (u < 0)
      break;
    done[u] = true;

    for (int d = 0; d < 4; d++) {
      int v = nodes[u].nbr[d];
      if (v >= 0 && dist[u] + nodes[u].len[d] < dist[v]) {
        dist[v] = dist[u] + nodes[u].len[d];
        prev[v] = u;
      }
    }
  }
}

// is node m on our line, ahead of prev (heading h) and before `limit` ms? (sideways error <= tol)
static bool onLineAhead(int prev, int h, int m, int32_t limit, int32_t tol) {
  int32_t ax = nodes[m].x - nodes[prev].x, ay = nodes[m].y - nodes[prev].y;
  int32_t ahead = ax * DX[h] + ay * DY[h];
  int32_t side = abs(ax * DY[h] - ay * DX[h]);
  return side <= tol && ahead > MATCH_TOL_MIN / 2 && ahead < limit - MATCH_TOL_MIN / 2;
}

// how far off a node can be and still count as the same one. grows with how far we
// drove since we were sure where we are, but stays under the shortest line we
// measured (MATCH_TOL_EDGE_FRAC of it), otherwise on a dense track it merges 2
// different crossings next to each other
static int32_t matchTol(uint32_t segMs) {

  uint32_t shortest = 0;
  for (int i = 0; i < nodeCount; i++)
    for (int d = 0; d < 4; d++)
      if (nodes[i].nbr[d] >= 0 && nodes[i].len[d] >= 150 && (shortest == 0 || nodes[i].len[d] < shortest))
        shortest = nodes[i].len[d];

  int32_t cap = shortest ? (int32_t)(shortest * MATCH_TOL_EDGE_FRAC) : MATCH_TOL_MAX;
  if (cap > MATCH_TOL_MAX) cap = MATCH_TOL_MAX;

  int32_t tol = (int32_t)((driftMs + segMs) * MATCH_TOL_FRAC);
  if (tol > cap) tol = cap;
  if (tol < MATCH_TOL_MIN) tol = MATCH_TOL_MIN;
  return tol;
}

// look for a node we already have ahead of us near (x, y) = we closed a loop.
// tolerance grows with how far we drove since we were sure where we are, but only up
// to MATCH_TOL_MAX, otherwise on a dense track it merges 2 different crossings.
// the node also has to fit what the sensors see now: every line we already drove
// from it has to be seen again (1 miss allowed).
// its exit facing us should be unexplored. if it doesnt have that exit at all the
// branch was probably missed the first time, still ok but it has to be closer.
// if its exit facing us is already connected to a node m that is between us and it,
// we drove over m without seeing it: *via = m (else -1)
static int findMatch(int prev, int h, int32_t x, int32_t y, uint32_t segMs, uint8_t sensed, int *via) {

  int back = opposite(h);
  int32_t tol = matchTol(segMs);

  int best = -1, bestVia = -1;
  int32_t bestScore = 0;

  for (int i = 0; i < nodeCount; i++) {

    node_t *n = &nodes[i];
    if (i == prev || n->circle) continue;

    // that side already connected: ok only if it goes back to a node we drove over
    int m = -1;
    if (n->nbr[back] >= 0) {
      int32_t limit = (n->x - nodes[prev].x) * DX[h] + (n->y - nodes[prev].y) * DY[h];
      m = n->nbr[back];
      for (int k = 0; k < 4 && m >= 0 && m != prev && nodes[m].nbr[back] >= 0 &&
                      onLineAhead(prev, h, m, limit, tol); k++)
        m = nodes[m].nbr[back];
      if (m < 0 || m == prev || nodes[m].nbr[back] >= 0 || nodes[m].circle || !onLineAhead(prev, h, m, limit, tol))
        continue;
    }

    // has to be in front of us
    int32_t ahead = (n->x - nodes[prev].x) * DX[h] + (n->y - nodes[prev].y) * DY[h];
    if (ahead <= 0) continue;

    int32_t dx = abs(n->x - x);
    int32_t dy = abs(n->y - y);
    bool hadExit = m >= 0 || (n->exits >> back & 1);
    int32_t t = hadExit ? tol : tol / 2;
    if (dx > t || dy > t) continue;

    // lines we already drove from this node, do we see them now?
    int missed = 0;
    for (int d = 0; d < 4; d++)
      if (d != back && n->nbr[d] >= 0 && !(sensed >> d & 1))
        missed++;
    if (missed > 1) continue;

    int32_t score = dx + dy + (hadExit ? 0 : tol) + missed * tol + (m >= 0 ? tol : 0);
    if (best < 0 || score < bestScore) {
      best = i;
      bestVia = m;
      bestScore = score;
    }
  }

  *via = bestVia;
  return best;
}

// we just made node cur. if it sits on the middle of an edge we already have, the
// car drove over this junction before without seeing it: cut that edge in two.
static void splitEdge(int cur, int prev, int h) {

  node_t *c = &nodes[cur];
  int32_t tol = matchTol(0);

  for (int a = 0; a < nodeCount; a++) {
    for (int d = 0; d < 2; d++) {                  // N and E, so every edge once
      int b = nodes[a].nbr[d];
      if (b < 0 || a == cur || b == cur || a == prev || b == prev) continue;
      if (d % 2 == h % 2) continue;                // we must cross it, not drive along it
      if (!(c->exits >> d & 1) && !(c->exits >> opposite(d) & 1)) continue;

      node_t *na = &nodes[a], *nb = &nodes[b];
      int32_t off, along, lo, hi;
      if (d == 0) { off = abs(c->x - na->x); along = c->y; lo = na->y; hi = nb->y; }
      else        { off = abs(c->y - na->y); along = c->x; lo = na->x; hi = nb->x; }
      if (lo > hi) { int32_t t2 = lo; lo = hi; hi = t2; }
      if (off > tol || along <= lo + MATCH_TOL_MIN / 2 || along >= hi - MATCH_TOL_MIN / 2) continue;

      // a -> cur -> b, split the length in the same ratio as the positions
      uint32_t total = na->len[d];
      int32_t da = abs(along - (d == 0 ? na->y : na->x));
      uint32_t la = (uint32_t)((uint64_t)total * da / (hi - lo));
      if (la == 0) la = 1;
      if (la >= total) la = total - 1;
      na->nbr[d] = -1;
      nb->nbr[opposite(d)] = -1;
      connect(a, d, cur, la);
      connect(cur, d, b, total - la);
      link_send("SPLIT node %d was missed between %d and %d", cur, a, b);
      return;
    }
  }
}

// leave the node in direction d
static char depart(int d, const char *why) {

  char move = REL_CH[(d - heading + 4) % 4];
  node_t *n = &nodes[curNode];
  char ex[5];
  exitsStr(n->exits, ex);

  link_send("NODE %d (%ld,%ld) exits=%s %s -> %c %s",
            curNode, (long)n->x, (long)n->y, ex, arriveHow, move, why);

  arriveHeading = heading;
  heading = d;

  if (rawLen < MAZE_MAX_MOVES) {
    rawPath[rawLen++] = move;
    rawPath[rawLen] = '\0';
  }

  return move;
}

// exploring

void maze_reset(void) {
  nodeCount = 0;
  newNode(0, 0, 1 << 0, true);        // node 0 = start circle, only exit is north
  curNode = 0;
  goalNode = -1;
  heading = 0;
  exploreDone = false;
  lastPlanTarget = -1;
  planRepeat = 0;
  driftMs = 0;
  routeLen = 0;
  rawLen = 0;
  rawPath[0] = '\0';
  bestLen = 0;
  bestPath[0] = '\0';
  bestNodeCount = 0;
}

// circle at the end of a new edge. theres only 2 circles (start + end)
// if we havent found the end yet: near the start = start, else its the end
// if we have: whichever one is closer
// returns 0 (start), goalNode, or -1 (end, first time)
static int matchCircle(int32_t x, int32_t y, uint32_t segMs) {

  int32_t toStart = abs(x - nodes[0].x) + abs(y - nodes[0].y);

  if (goalNode < 0) {
    int32_t tol = (int32_t)((driftMs + segMs) * CIRCLE_TOL_FRAC);
    if (tol < CIRCLE_TOL_MIN) tol = CIRCLE_TOL_MIN;
    if (tol > CIRCLE_TOL_MAX) tol = CIRCLE_TOL_MAX;
    return toStart <= tol ? 0 : -1;
  }

  int32_t toGoal = abs(x - nodes[goalNode].x) + abs(y - nodes[goalNode].y);
  return toStart <= toGoal ? 0 : goalNode;
}

void maze_arrive(uint8_t relExits, bool circle, uint32_t segMs) {

  int h = heading;
  int back = opposite(h);

  // sensor exits -> absolute directions (+ the way we came from)
  uint8_t absExits = 1 << back;
  if (!circle)
    for (int r = 0; r < 4; r++)
      if (relExits >> r & 1)
        absExits |= 1 << ((h + r) % 4);

  int prev = curNode;
  node_t *p = &nodes[prev];
  int cur;

  if (p->nbr[h] >= 0) {

    // known edge so we know where we are
    cur = p->nbr[h];
    uint32_t total = p->len[h];
    bool skipped = false;

    // we may have driven over junctions without seeing them. if we drove a lot
    // further than this edge and the next node on the same line fits the distance
    // much better, then we are at that one
    for (int k = 0; k < 3 && !circle; k++) {
      node_t *c = &nodes[cur];
      int nx = c->nbr[h];
      if (c->circle || nx < 0) break;
      uint32_t more = total + c->len[h];
      int32_t e1 = abs((int32_t)segMs - (int32_t)total);
      int32_t e2 = abs((int32_t)segMs - (int32_t)more);
      if (e2 + MATCH_TOL_MIN / 2 >= e1) break;
      link_send("MISSED node %d on the way (known line)", cur);
      cur = nx;
      total = more;
      skipped = true;
    }

    // average the length (not when we skipped a node, then it is two edges)
    if (!skipped) {
      uint32_t len = (p->len[h] + segMs) / 2;
      p->len[h] = len;
      nodes[cur].len[back] = len;
    }
    arriveHow = skipped ? "known (skipped)" : "known";
    driftMs = 0;

    // v1.31: a node we called a circle shows up as a normal junction now: it was only a wide
    // crossing, so it is not the end (and the start is node 0, which is never changed)
    if (!circle && cur != 0 && nodes[cur].circle) {
      nodes[cur].circle = false;
      if (goalNode == cur)
        goalNode = -1;
      link_send("NODE %d was not a circle (it has side lines), END forgotten", cur);
    }

  } else {

    int32_t x = p->x + DX[h] * (int32_t)segMs;
    int32_t y = p->y + DY[h] * (int32_t)segMs;

    // a dead end can only be reached one way, so it is always new
    bool deadEnd = !circle && absExits == (1 << back);
    int via = -1, over = -1;
    cur = circle ? matchCircle(x, y, segMs)
         : deadEnd ? -1 : findMatch(prev, h, x, y, segMs, absExits, &via);

    if (cur >= 0 && via >= 0) {
      // we drove over node via without seeing it, then the known edge via -> cur
      uint32_t known = nodes[via].len[h];
      connect(prev, h, via, segMs > known + 50 ? segMs - known : 50);
      nodes[cur].exits |= absExits;
      link_send("MISSED node %d on the way (drove over it)", via);
      arriveHow = "loop";
      driftMs = 0;
      curNode = cur;
      return;
    }

    if (circle && cur == 0) {
      // back at the start, so we know where we are again. it only has one line
      // so we came in heading south (solve still leaves going north)
      p->nbr[h] = 0;
      p->len[h] = segMs;
      curNode = 0;
      heading = 2;
      driftMs = 0;
      arriveHow = "START again";
      return;
    }

    if (cur >= 0) {
      arriveHow = circle ? "END again" : "loop";
      driftMs = 0;
    } else {
      cur = newNode(x, y, absExits, circle);
      if (cur < 0) {
        link_send("ERR map full (%d nodes)", MAZE_MAX_NODES);
        exploreDone = true;
        return;
      }
      arriveHow = "new";
      driftMs += segMs;
      nodes[cur].exits |= absExits;
      if (!circle && !deadEnd)
        splitEdge(cur, prev, h);

      // a known junction between prev and here whose lines this way arent explored:
      // we drove over it. go prev -> it -> here instead of prev -> here
      int32_t tol = matchTol(segMs);
      over = -1;
      int32_t overAhead = 0;
      for (int m = 0; m < nodeCount; m++) {
        if (m == prev || m == cur || nodes[m].circle) continue;
        if (nodes[m].nbr[back] >= 0 || nodes[m].nbr[h] >= 0) continue;
        if (!onLineAhead(prev, h, m, (int32_t)segMs, tol)) continue;
        int32_t a = (nodes[m].x - p->x) * DX[h] + (nodes[m].y - p->y) * DY[h];
        if (over < 0 || a < overAhead) { over = m; overAhead = a; }
      }
      if (over >= 0) {
        connect(prev, h, over, (uint32_t)overAhead);
        connect(over, h, cur, segMs - (uint32_t)overAhead);
        link_send("MISSED node %d on the way (drove over it)", over);
      }
    }

    if (over < 0)
      connect(prev, h, cur, segMs);
  }

  if (!circle)
    nodes[cur].exits |= absExits;     // add any branch we missed last time

  if (circle && cur != 0 && goalNode < 0) {
    nodes[cur].circle = true;
    goalNode = cur;
    arriveHow = "END";
  }

  curNode = cur;
}

char maze_next_move(void) {

  if (exploreDone)
    return 'D';

  node_t *n = &nodes[curNode];

  // 1. unexplored branch here? order: right, straight, left, back
  static const int PREF_RIGHT[4] = { REL_R, REL_S, REL_L, REL_B };
  static const int PREF_LEFT[4]  = { REL_L, REL_S, REL_R, REL_B };
  const int *PREF = TRAIN_LEFT_FIRST ? PREF_LEFT : PREF_RIGHT;   // v1.37
  for (int k = 0; k < 4; k++) {
    int d = (heading + PREF[k]) % 4;
    if ((n->exits >> d & 1) && !(n->skip >> d & 1) && n->nbr[d] < 0) {
      routeLen = 0;
      lastPlanTarget = -1;
      planRepeat = 0;
      return depart(d, "explore");
    }
  }

  // 2. keep going on the route we planned
  if (routeLen > 0 && route[routePos] == curNode && routePos + 1 < routeLen) {
    int next = route[++routePos];
    if (routePos == routeLen - 1)
      routeLen = 0;
    int d = dirTo(curNode, next);
    if (d >= 0)
      return depart(d, "route");
  }
  routeLen = 0;

  // 3. go to the closest node that still has an unexplored branch
  uint32_t dist[MAZE_MAX_NODES];
  int16_t prev[MAZE_MAX_NODES];
  dijkstra(curNode, dist, prev);

  int target = -1;
  for (int tries = 0; tries < MAZE_MAX_NODES; tries++) {
    target = -1;
    for (int i = 0; i < nodeCount; i++)
      if (hasUnexplored(i) && dist[i] != NO_DIST && (target < 0 || dist[i] < dist[target]))
        target = i;

    if (target < 0)
      break;

    if (target == lastPlanTarget) planRepeat++;
    else { lastPlanTarget = target; planRepeat = 1; }

    if (planRepeat <= PLAN_MAX_TRIES)
      break;

    // we planned to this node again and again and never got there (the map or a turn
    // is wrong): give up on its unexplored branches so we dont drive in circles forever
    for (int d = 0; d < 4; d++)
      if ((nodes[target].exits >> d & 1) && nodes[target].nbr[d] < 0)
        nodes[target].skip |= 1 << d;
    link_send("GIVE UP on node %d: planned a route to it %d times and never got there", target, PLAN_MAX_TRIES);
    lastPlanTarget = -1;
    planRepeat = 0;
  }

  if (target < 0) {
    // everything is mapped: drive back to the end circle and stop there (v1.28)
    if (goalNode >= 0 && curNode != goalNode && dist[goalNode] != NO_DIST) {
      link_send("NODE %d %s -> every branch explored, going back to the end", curNode, arriveHow);
      target = goalNode;
    } else {
      exploreDone = true;
      link_send("NODE %d %s -> every branch explored", curNode, arriveHow);
      return 'D';
    }
  }

  int len = 0;
  int16_t tmp[MAZE_MAX_NODES];
  for (int v = target; v >= 0 && len < MAZE_MAX_NODES; v = prev[v])
    tmp[len++] = v;
  for (int i = 0; i < len; i++)
    route[i] = tmp[len - 1 - i];

  routeLen = len;
  routePos = 1;
  if (routePos == routeLen - 1)
    routeLen = 0;

  link_send("PLAN go to node %d (%d edges)", target, len - 1);
  return depart(dirTo(curNode, route[1]), "backtrack");
}

void maze_force_move(char move) {
  const char *p = strchr(REL_CH, move);
  int d = (heading + (p ? (int)(p - REL_CH) : 0)) % 4;
  nodes[curNode].exits |= 1 << d;
  routeLen = 0;
  depart(d, "forced");
}

void maze_turn_correct(int rel) {

  int d = (arriveHeading + rel) % 4;
  if (d == heading)
    return;

  node_t *n = &nodes[curNode];
  if (n->nbr[heading] < 0)
    n->exits &= ~(1 << heading);      // that branch wasnt real (we spun past where it should be)
  n->exits |= 1 << d;

  link_send("FIX node %d: turned %c not %c, no line %c",
            curNode, REL_CH[rel], REL_CH[(heading - arriveHeading + 4) % 4], DIR_CH[heading]);

  heading = d;
  routeLen = 0;
  if (rawLen > 0)
    rawPath[rawLen - 1] = REL_CH[rel];
}

bool maze_explored(void) {
  return exploreDone;
}

bool maze_goal_found(void) {
  return goalNode >= 0;
}

// shortest path

bool maze_compute_best(void) {

  bestLen = 0;
  bestPath[0] = '\0';
  bestNodeCount = 0;

  if (goalNode < 0)
    return false;

  uint32_t dist[MAZE_MAX_NODES];
  int16_t prev[MAZE_MAX_NODES];
  dijkstra(0, dist, prev);

  if (dist[goalNode] == NO_DIST)
    return false;

  int16_t tmp[MAZE_MAX_NODES];
  int k = 0;
  for (int v = goalNode; v >= 0 && k < MAZE_MAX_NODES; v = prev[v])
    tmp[k++] = v;
  for (int i = 0; i < k; i++)
    bestNodes[i] = tmp[k - 1 - i];
  bestNodeCount = k;

  // one move per node from start to end
  uint32_t sinceMove = 0;
  for (int i = 1; i < k - 1; i++) {

    sinceMove += nodes[bestNodes[i - 1]].len[dirTo(bestNodes[i - 1], bestNodes[i])];
    int in = dirTo(bestNodes[i - 1], bestNodes[i]);
    int out = dirTo(bestNodes[i], bestNodes[i + 1]);
    int rel = (out - in + 4) % 4;

    // straight-through nodes (no side branch) wont be seen when solving
    // so they shouldnt take a move
    uint8_t e = nodes[bestNodes[i]].exits;
    if (rel == REL_S && e == ((1 << opposite(in)) | (1 << out)))
      continue;

    if (bestLen < MAZE_MAX_MOVES) {
      bestDist[bestLen] = sinceMove;
      bestPath[bestLen++] = REL_CH[rel];
    }
    sinceMove = 0;
  }
  bestPath[bestLen] = '\0';
  if (k >= 2)
    sinceMove += nodes[bestNodes[k - 2]].len[dirTo(bestNodes[k - 2], bestNodes[k - 1])];
  bestDist[bestLen] = sinceMove;

  link_send("SHORTEST length=%lu ms through %d nodes", (unsigned long)dist[goalNode], k);
  return true;
}

// solving: the car found a junction (L/S/R = branches it sees), driven = ms since the
// last move of the path. uses the distances from the map to catch junctions the
// sensors missed or made up:
//   - way too early for the next planned junction: not real, go straight
//   - driven past the planned junction already and its move was S: we went over it
//     without seeing it, thats fine, skip that step
static char handRule(bool left, bool straight, bool right) {
  if (right)    return 'R';
  if (straight) return 'S';
  if (left)     return 'L';
  return 'B';
}

static bool canDo(char m, bool left, bool straight, bool right) {
  return (m == 'L' && left) || (m == 'S' && straight) || (m == 'R' && right);
}

char maze_solve_move(int *step, bool left, bool straight, bool right, uint32_t driven) {

  // planned S junctions we already drove past without seeing them
  // (an old saved path has no distances, then this is all skipped)
  while (*step < bestLen - 1 && bestPath[*step] == 'S' && bestDist[*step] > 0 &&
         driven > bestDist[*step] + bestDist[*step + 1] / 2) {
    driven -= bestDist[*step];
    (*step)++;
    link_send("STEP %d/%d S (drove over it)", *step, bestLen);
  }

  if (*step >= bestLen) {
    char m = handRule(left, straight, right);
    link_send("WARN path used up before the end, taking %c", m);
    return m;
  }

  char planned = bestPath[*step];
  bool tooEarly = driven < bestDist[*step] / 2;

  if (tooEarly && straight) {
    link_send("WARN junction too early (%lu of %lu ms), going straight",
              (unsigned long)driven, (unsigned long)bestDist[*step]);
    return 'S';
  }

  if (canDo(planned, left, straight, right)) {
    (*step)++;
    link_send("STEP %d/%d %c", *step, bestLen, planned);
    return planned;
  }

  if (straight) {
    link_send("WARN unexpected node L%d S%d R%d, going straight", left, straight, right);
    return 'S';
  }

  char m = handRule(left, straight, right);
  (*step)++;
  link_send("WARN planned %c not possible, taking %c", planned, m);
  return m;
}

const char *maze_best(void) { return bestPath; }
int maze_best_len(void)     { return bestLen; }
const char *maze_raw(void)  { return rawPath; }

// send the map to the pc

void maze_send_map(void) {

  if (nodeCount <= 1)
    return;

  link_send_wait("MAP BEGIN %d", nodeCount);

  for (int i = 0; i < nodeCount; i++) {
    char ex[5];
    exitsStr(nodes[i].exits, ex);
    link_send_wait("MAP N %d %ld %ld %s %c", i, (long)nodes[i].x, (long)nodes[i].y, ex,
                   i == 0 ? 'S' : (i == goalNode ? 'E' : '-'));
  }

  for (int i = 0; i < nodeCount; i++)
    for (int d = 0; d < 4; d++)
      if (nodes[i].nbr[d] > i)
        link_send_wait("MAP E %d %d %lu", i, nodes[i].nbr[d], (unsigned long)nodes[i].len[d]);

  // path as node ids, a few per line
  char line[LINK_MSG_LEN];
  int pos = 0;
  for (int i = 0; i < bestNodeCount; i++) {
    if (pos == 0)
      pos = snprintf(line, sizeof(line), "MAP P");
    pos += snprintf(line + pos, sizeof(line) - pos, " %d", bestNodes[i]);
    if (pos > LINK_MSG_LEN - 12 || i == bestNodeCount - 1) {
      link_send_wait("%s", line);
      pos = 0;
    }
  }

  link_send_wait("MAP END");
}

// flash (nvs)

bool maze_save(void) {

  nvs_handle_t h;
  if (nvs_open("maze", NVS_READWRITE, &h) != ESP_OK)
    return false;

  bool ok = nvs_set_str(h, "raw", rawPath) == ESP_OK &&
            nvs_set_str(h, "best", bestPath) == ESP_OK &&
            nvs_set_blob(h, "bestd", bestDist, sizeof(uint32_t) * (bestLen + 1)) == ESP_OK &&
            nvs_commit(h) == ESP_OK;

  nvs_close(h);
  return ok;
}

void maze_forget(void) {

  maze_reset();

  nvs_handle_t h;
  if (nvs_open("maze", NVS_READWRITE, &h) == ESP_OK) {
    nvs_erase_all(h);
    nvs_commit(h);
    nvs_close(h);
  }
}

bool maze_load(void) {

  nvs_handle_t h;
  if (nvs_open("maze", NVS_READONLY, &h) != ESP_OK)
    return false;

  size_t len = sizeof(rawPath);
  if (nvs_get_str(h, "raw", rawPath, &len) == ESP_OK)
    rawLen = strlen(rawPath);

  len = sizeof(bestPath);
  bool ok = nvs_get_str(h, "best", bestPath, &len) == ESP_OK;
  bestLen = ok ? strlen(bestPath) : 0;

  // distances (saved since v1.17), without them the solve just ignores distance
  len = sizeof(bestDist);
  if (nvs_get_blob(h, "bestd", bestDist, &len) != ESP_OK || len != sizeof(uint32_t) * (bestLen + 1))
    memset(bestDist, 0, sizeof(bestDist));

  nvs_close(h);
  return ok && bestLen > 0;
}
