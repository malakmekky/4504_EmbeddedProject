// simulator 2: the lab track (photo 26 Nov) + other mazes, with the sensor mistakes
// we saw in the logs:
//   - noisy distances (DIST_NOISE)
//   - a whole junction missed, car drives straight over it (MISS_JUNCTION)
//   - a side branch not seen (MISS_BRANCH)
//   - a branch seen that isnt there, e.g. tape overhang at a corner (GHOST)
// training uses main/maze.c, then the solve run is replayed on the real track with
// the same mistakes. counts how often the solve takes the real shortest path.
//
// build: see run2.sh
#include <stdio.h>
#include <stdlib.h>
#include <stdarg.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>
#include "maze.h"

#ifndef FIX
#define FIX 1
#endif

int verbose = 0;
void link_send(const char *f, ...) { if(!verbose) return; va_list a; va_start(a,f); vprintf(f,a); va_end(a); printf("\n"); }
void link_send_wait(const char *f, ...) { if(!verbose) return; va_list a; va_start(a,f); vprintf(f,a); va_end(a); printf("\n"); }

double DIST_NOISE = 0.15, MISS_JUNCTION = 0.10, MISS_BRANCH = 0.10, GHOST = 0.05;

typedef struct { int x, y; int nb[4]; } tnode;
tnode T[64]; int TN = 0, startN, goalN, UNIT = 225, bestTrue = 0;
int add(int x,int y){ T[TN].x=x; T[TN].y=y; for(int d=0;d<4;d++) T[TN].nb[d]=-1; return TN++; }
int at(int x,int y){ for(int i=0;i<TN;i++) if(T[i].x==x&&T[i].y==y) return i; return add(x,y); }
void edge(int x1,int y1,int x2,int y2){ int a=at(x1,y1), b=at(x2,y2); int d = x2>x1?1: x2<x1?3: y2>y1?0:2; T[a].nb[d]=b; T[b].nb[(d+2)%4]=a; }
int len(int a,int d){ int b=T[a].nb[d]; return abs(T[a].x-T[b].x)+abs(T[a].y-T[b].y); }
double rnd(void){ return (double)rand()/RAND_MAX; }
uint32_t segOf(int a,int d){ return (uint32_t)(len(a,d)*UNIT*(1.0 + DIST_NOISE*(2*rnd()-1))); }
int relOf(char m){ return strchr("SRBL",m)-"SRBL"; }
bool isCircle(int i){ return i==startN || i==goalN; }
int sides(int cur,int h){ int c=0; for(int r=1;r<4;r+=2) if(T[cur].nb[(h+r)%4]>=0) c++; return c; }

// true shortest start->goal (BFS weighted, small graph)
int trueShortest(void){
  int dist[64]; bool done[64]; for(int i=0;i<TN;i++){dist[i]=1<<29;done[i]=0;} dist[startN]=0;
  for(;;){ int u=-1; for(int i=0;i<TN;i++) if(!done[i]&&(u<0||dist[i]<dist[u])) u=i; if(u<0||dist[u]>=1<<29) break; done[u]=1;
    for(int d=0;d<4;d++){ int v=T[u].nb[d]; if(v>=0&&dist[u]+len(u,d)<dist[v]) dist[v]=dist[u]+len(u,d);} }
  return dist[goalN];
}

// robot spins from heading h (sitting on node cur) towards dir; ends on the first real line
int spinResult(int cur,int h,int rel){
  int step = rel==1 ? 1 : 3;     // R clockwise, L anticlockwise
  for(int k=1;k<=3;k++){ int d=(h+step*k)%4; if(T[cur].nb[d]>=0) return d; }
  return (h+2)%4;
}

int train(void){
  maze_reset();
  int cur=startN, h=0, moves=0; uint32_t seg=0;
  while(moves++ < 600){
    if(T[cur].nb[h]<0){ printf("BUG no line ahead (node %d h %d)\n",cur,h); return 0; }
    seg += segOf(cur,h); cur = T[cur].nb[h];
    if(cur<0){ printf("BUG drove into nothing\n"); return 0; }
    int back=(h+2)%4;
    bool straight = T[cur].nb[h]>=0;
    if(!isCircle(cur) && straight && sides(cur,h)>0 && rnd()<MISS_JUNCTION){ if(verbose) printf("   (true: drove over junction at %d,%d)\n",T[cur].x,T[cur].y); continue; }  // drove over it
    if(!isCircle(cur) && straight && sides(cur,h)==0) continue;                          // plain line
    uint8_t rel=0;
    if(!isCircle(cur)){
      for(int r=0;r<4;r++){ if(r==2) continue; int d=(h+r)%4; if(T[cur].nb[d]<0) continue;
        if(r!=0 && rnd()<MISS_BRANCH) continue; rel |= 1<<r; }
      if(rel==0 && !straight){ for(int r=1;r<4;r+=2) if(T[cur].nb[(h+r)%4]>=0) rel|=1<<r; }  // corner: line ends, U-turn finds it
      for(int r=1;r<4;r+=2) if(T[cur].nb[(h+r)%4]<0 && rnd()<GHOST) rel|=1<<r;
    }
    if(!isCircle(cur) && rel==1) continue;            // only straight seen = not a junction to the car
    bool deadEnd = !isCircle(cur) && rel==0;
    if(verbose) printf("   (true: at %d,%d heading %c, sees rel %x)\n",T[cur].x,T[cur].y,"NESW"[h],rel);
    maze_arrive(rel, isCircle(cur), seg); seg=0;
    char m = maze_next_move();
    if(m=='D') break;
    if(deadEnd && m!='B'){ printf("BUG dead end gave %c\n",m); return 0; }
    int want=(h+relOf(m))%4;
    if(m=='B') h=back;
    else if(T[cur].nb[want]>=0) h=want;
    else {
      if(m=='S'){ printf("BUG straight into nothing\n"); return 0; }
      int got=spinResult(cur,h,relOf(m));
#if FIX
      maze_turn_correct((got-h+4)%4);
#endif
      h=got;
    }
  }
  return moves;
}

#if !FIX
// solve logic as it is in robot.c before the fix
char maze_solve_move(int *step, bool L, bool S, bool R, uint32_t driven){
  int total=maze_best_len(); (void)driven;
  char hr = R?'R':S?'S':L?'L':'B';
  if(*step>=total) return hr;
  char p=maze_best()[*step];
  if((p=='L'&&L)||(p=='S'&&S)||(p=='R'&&R)||p=='B'){ (*step)++; return p; }
  if(S) return 'S';
  (*step)++; return hr;
}
#endif

// solve run on the real track, with the same sensor mistakes
int solve(void){
  const char *best=maze_best(); int total=maze_best_len();
  int cur=startN, h=0, step=0, dist=0; uint32_t driven=0;
  for(int guard=0; guard<200; guard++){
    if(T[cur].nb[h]<0) return 0;
    uint32_t s=segOf(cur,h); dist+=len(cur,h); driven+=s; cur=T[cur].nb[h];
    if(cur<0) return 0;
    if(cur==goalN) return dist;
    if(cur==startN) return 0;
    bool straight=T[cur].nb[h]>=0; int ns=sides(cur,h);
    if(straight && ns==0) continue;
    if(straight && rnd()<MISS_JUNCTION) continue;
    bool L=T[cur].nb[(h+3)%4]>=0, R=T[cur].nb[(h+1)%4]>=0, S=straight;
    if(L && rnd()<MISS_BRANCH && (S||R)) L=false;
    if(R && rnd()<MISS_BRANCH && (S||L)) R=false;
    bool gL=!L && rnd()<GHOST, gR=!R && rnd()<GHOST;
    if(!L&&!S&&!R){ h=(h+2)%4; continue; }   // dead end
    char m = maze_solve_move(&step, L||gL, S, R||gR, driven);
    driven=0;
    int want=(h+relOf(m))%4;
    if(m=='B') h=(h+2)%4;
    else if(T[cur].nb[want]>=0) h=want;
    else h=spinResult(cur,h,relOf(m));
    (void)total;
  }
  return 0;
}

void mazeLab(void){ // the lab track, start bottom right facing west (= N here)
  TN=0; UNIT=225; startN=at(0,0);
  edge(0,0,0,4);            // start -> corner A
  edge(0,4,4,4);            // A -> B (cross)
  edge(4,4,4,2); edge(4,2,4,-1); edge(4,2,6,2);       // B -> C -> dead end, C -> dead end
  edge(4,4,4,6);            // B -> F
  edge(4,6,0,6); edge(0,6,0,11);                       // F -> G -> dead end
  edge(4,6,7,6); edge(7,6,8,6);                        // F -> I -> L
  edge(7,6,7,9); edge(7,9,3,9);                        // I -> J -> dead end
  edge(4,4,8,4);            // B -> N (cross)
  edge(8,4,8,6);            // N -> L
  edge(8,4,8,1); edge(8,1,10,1);                       // N -> P -> Q
  edge(8,4,10,4);           // N -> O
  edge(10,1,10,4); edge(10,4,10,6);                    // Q -> O -> M
  edge(10,6,8,6);           // M -> L
  edge(8,6,8,9); edge(8,9,10,9);                       // L -> R -> end
  goalN=at(10,9);
}
void maze1(void){ TN=0; UNIT=400; startN=at(0,0);
  edge(0,0,0,1); edge(0,1,0,2); edge(0,1,1,1); edge(0,2,1,2); edge(0,2,-1,2);
  edge(1,1,1,2); edge(1,1,2,1); edge(1,2,1,3); edge(1,3,2,3); edge(1,3,1,4);
  edge(2,3,2,1); edge(2,1,3,1); goalN=at(3,1); }
void maze2(void){ TN=0; UNIT=300; startN=at(0,0);
  edge(0,0,0,1); edge(0,1,-2,1); edge(-2,1,-2,4); edge(-2,4,-2,5); edge(-2,4,1,4); edge(1,4,2,4);
  edge(2,4,2,2); edge(2,2,2,1); edge(2,1,0,1); edge(0,1,0,2); edge(0,2,1,2); edge(1,2,2,2);
  edge(1,2,1,3); edge(1,3,1,4); edge(1,3,0,3); edge(0,3,0,2); goalN=at(-2,5); }
void maze3(void){ TN=0; UNIT=300; startN=at(0,0);
  edge(0,0,0,2); edge(0,2,-1,2); edge(0,2,0,3); edge(0,2,2,2); edge(2,2,2,1); edge(2,2,2,4);
  edge(0,3,1,3); edge(0,3,0,4); edge(0,4,-2,4); edge(-2,4,-2,5); edge(0,4,0,5); goalN=at(-2,5); }
void maze5(void){ // 3x3 grid of squares, end far corner (lots of loops)
  TN=0; UNIT=250; startN=at(0,-1); edge(0,-1,0,0);
  for(int x=0;x<=3;x++) for(int y=0;y<=3;y++){ if(x<3) edge(x*2,y*2,x*2+2,y*2); if(y<3) edge(x*2,y*2,x*2,y*2+2); }
  edge(6,6,6,7); goalN=at(6,7); }

void (*MAZES[])(void)={mazeLab,maze1,maze2,maze3,maze5};
const char *NAMES[]={"lab track","maze1","maze2","tree","grid"};

int main(int argc,char**argv){
  int runs = argc>1 ? atoi(argv[1]) : 200;
  if(argc>2){ DIST_NOISE=atof(argv[2]); MISS_JUNCTION=atof(argv[3]); MISS_BRANCH=atof(argv[4]); GHOST=atof(argv[5]); }
  printf("noise: dist %.2f, missed junction %.2f, missed branch %.2f, ghost branch %.2f\n",
         DIST_NOISE, MISS_JUNCTION, MISS_BRANCH, GHOST);
  int allOk=0, allTot=0;
  for(int m=0;m<5;m++){
    int ok=0, reached=0;
    for(int s=1;s<=runs;s++){
      MAZES[m](); srand(s*7919+m);
      int want=trueShortest();
      if(!train()) continue;
      if(!maze_goal_found()||!maze_compute_best()) continue;
      int d=solve();
      if(d) reached++;
      if(d==want) ok++;
    }
    printf("  %-10s shortest path %3d/%d   reached end %3d/%d\n", NAMES[m], ok, runs, reached, runs);
    allOk+=ok; allTot+=runs;
  }
  printf("total shortest %d/%d\n", allOk, allTot);
  return 0;
}
