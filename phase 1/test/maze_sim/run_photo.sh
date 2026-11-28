#!/bin/sh
# the maze from the 28 Nov photo through main/maze.c, see sim_photo.c
# usage: ./run_photo.sh [runs] [dist_noise missed_junction missed_branch ghost_branch]
cd "$(dirname "$0")"
cc -std=c11 -O2 -w -Istub -I../../main sim_photo.c ../../main/maze.c -o /tmp/maze_sim_photo && /tmp/maze_sim_photo "$@"
