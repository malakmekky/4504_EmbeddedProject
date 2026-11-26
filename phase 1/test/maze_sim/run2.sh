#!/bin/sh
# runs main/maze.c on the lab track + 4 other mazes, with the sensor mistakes from the logs
# usage: ./run2.sh [runs] [dist_noise missed_junction missed_branch ghost_branch]
#   e.g. ./run2.sh 200 0.15 0.05 0.05 0.03
cd "$(dirname "$0")"
cc -std=c11 -O2 -w -Istub -I../../main sim2.c ../../main/maze.c -o /tmp/maze_sim2 && /tmp/maze_sim2 "$@" | grep -v "^BUG"
