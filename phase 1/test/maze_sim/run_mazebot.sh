#!/bin/sh
# the robot's own logic (main/mazebot.cpp) on the photo maze, see sim_mazebot.cpp
# usage: ./run_mazebot.sh [runs] [dist_noise missed_branch ghost_branch missed_junction] [verbose_run]
cd "$(dirname "$0")"
mkdir -p /tmp/mazebot_sim && cp ../../main/mazebot.cpp /tmp/mazebot_sim/mazebot_host.cpp
c++ -std=c++17 -O1 -w -Ihost -I/tmp/mazebot_sim sim_mazebot.cpp -o /tmp/mazebot_sim/sim && /tmp/mazebot_sim/sim "$@"
