SIMULATION of training + solving + live map (v1.42, no firmware change, no robot involved)

What it is
  main/maze.c (the car's real map code: exploring every branch, loop detection, Dijkstra, solve steps) was run
  on the maze drawn in Maze_1.pdf. The messages the car would send were recorded in pc_app/demo/demo_events.txt
  and maze_demo.py plays them back as the live map. Everything on screen says SIMULATION.
  It is NOT a recording of the real robot, say so when you show it.

Play it (copy the files into phase 1 keeping the folders; needs matplotlib, already in requirements.txt)
  Windows:  .\.venv\Scripts\python maze_demo.py            (from phase 1\pc_app)
  Mac:      .venv/bin/python maze_demo.py
  options:  --speed 2   --show-maze (faint real maze underneath)   --video demo.mp4 (needs ffmpeg)   --png final.png

Make a new recording (needs a C compiler, e.g. on the Mac: xcode-select --install)
  cd test/maze_sim
  cc -std=c11 -w -Istub -I../../main demo_maze1.c ../../main/maze.c -o demo_maze1
  ./demo_maze1 > ../../pc_app/demo/demo_events.txt        (optional argument: ./demo_maze1 0.03 = +-3% timing noise)

Result on this maze: 20 nodes mapped, "MAZE EXPLORED", raw path LRRLBRRSRBLRRLBRRSBRBRRRLLSLLLBSSL,
shortest path LSRSL (5 moves, 8700 ms in the simulation): START - B - C - D - L - R - END (corners and junctions named in demo_maze1.c).
Note: there are two routes of exactly the same length in the drawing (C-D-L and C-H-K-L, 1060 px each).
With exact timing the code picks C-D-L. On the real car the measured times decide, so either can be chosen.

Version entry (add to the .rtf): v1.42 - added pc_app/maze_demo.py, pc_app/demo/demo_events.txt and test/maze_sim/demo_maze1.c: a simulated training/solving run on Maze_1 with a live map, using the real maze.c. No firmware change.
