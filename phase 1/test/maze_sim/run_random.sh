#!/bin/sh
# 80 (or N) randomly generated mazes through main/maze.c, see sim_random.c
# usage: ./run_random.sh [maps] [dist_noise missed_junction missed_branch ghost_branch]
cd "$(dirname "$0")"
cc -std=c11 -O2 -w -Istub -I../../main sim_random.c ../../main/maze.c -o /tmp/maze_sim_random && /tmp/maze_sim_random "$@" | grep -v "^BUG"
