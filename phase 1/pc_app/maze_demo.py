#!/usr/bin/env python3
"""
maze_demo.py - SIMULATION of the training and solving phase with a live map. No robot needed.

What it is: the real map code of the car (main/maze.c: exploring every branch, loop
detection, Dijkstra shortest path, solve steps) was run on the maze drawn in Maze_1.pdf, and
every message the car would send was recorded in demo/demo_events.txt (made by
test/maze_sim/demo_maze1.c). This program plays that recording back as the live map.
Everything on screen is marked SIMULATION. It is not a run of the robot.

    python maze_demo.py                  play in a window
    python maze_demo.py --speed 2        twice as fast
    python maze_demo.py --show-maze      also draw the real maze lines faintly underneath
    python maze_demo.py --video demo.mp4 save as a video instead (needs ffmpeg)
    python maze_demo.py --png demo.png   save the final picture only

    Mac:      .venv/bin/python maze_demo.py
    Windows:  .\\.venv\\Scripts\\python maze_demo.py
"""

import argparse
import math
import pathlib
import re
import sys

import matplotlib

HERE = pathlib.Path(__file__).resolve().parent
EVENTS = HERE / "demo" / "demo_events.txt"

DIRS = {"N": (0, 1), "E": (-1, 0), "S": (0, -1), "W": (1, 0)}   # in plot (page) directions
STUB = 450          # ms, length of the "not driven yet" stubs
PX_SPEED = 520      # drawing pixels per second at --speed 1
FPS = 20
PAUSE = 0.35        # seconds standing at every junction
LOG_LINES = 17


def to_plot(x, y):
    """map frame of the car (x east, y north, start leaves north) -> page orientation
    of the printed maze: the start leaves downwards, so the picture matches the paper."""
    return -x, y


def load(path):
    true_pos, true_edges, events = {}, [], []
    for line in path.read_text().splitlines():
        f = line.split()
        if not f:
            continue
        if f[0] == "TRUE":
            true_pos[int(f[1])] = (int(f[2]) * 3, int(f[3]) * 3, f[4])   # px -> ms (3 ms per px)
        elif f[0] == "TRUEEDGE":
            true_edges.append((int(f[1]), int(f[2])))
        else:
            events.append(line)
    return true_pos, true_edges, events


class Show:
    def __init__(self, true_pos, true_edges, events, speed, show_maze):
        self.tp, self.te, self.events = true_pos, true_edges, events
        self.speed, self.show_maze = speed, show_maze
        self.ox, self.oy = self.tp[0][0], self.tp[0][1]
        self.reset_state()
        self.frames = self.schedule()

    # ---- state shown on screen ----
    def reset_state(self):
        self.phase = "TRAINING"
        self.nodes = {0: {"pos": (0, 0), "exits": "N", "tag": "S"}}
        self.edges = set()
        self.cur = 0
        self.last_true = 0
        self.car = self.tp_xy(0)
        self.log = []
        self.best_ids = []
        self.solve_done = set()
        self.map_nodes, self.map_edges, self.map_path = {}, [], []
        self.end_found = False
        self.banner = ""

    def tp_xy(self, i):
        x, y, _ = self.tp[i]
        return (x - self.ox, y - self.oy)

    # ---- turn the recording into a list of frames (each frame = list of small actions) ----
    def schedule(self):
        frames = []
        pause = max(1, int(PAUSE * FPS / self.speed))
        for ev in self.events:
            f = ev.split()
            if f[0] == "PHASE":
                frames.append([("phase", f[1])])
                frames += [[]] * pause
            elif f[0] == "DRIVE":
                a, b = int(f[1]), int(f[2])
                (xa, ya), (xb, yb) = self.tp_xy(a), self.tp_xy(b)
                dist_px = (abs(xa - xb) + abs(ya - yb)) / 3
                n = max(2, int(dist_px / (PX_SPEED * self.speed) * FPS))
                for k in range(1, n + 1):
                    t = k / n
                    frames.append([("car", xa + (xb - xa) * t, ya + (yb - ya) * t)])
            elif f[0] == "ARRIVE":
                frames.append([("at", int(f[1]))])
                frames += [[]] * pause
            elif f[0] == "LOG":
                frames.append([("log", ev[4:])])
            elif f[0] == "ERROR":
                frames.append([("log", ev)])
        frames += [[]] * (FPS * 4)
        return frames

    # ---- apply one action ----
    def apply(self, op):
        kind = op[0]
        if kind == "phase":
            if op[1] == "SOLVE":
                self.phase = "SOLVING"
                self.solve_done = set()
                self.cur = 0
            elif op[1] == "DONE":
                self.phase = "DONE"
        elif kind == "car":
            self.car = (op[1], op[2])
        elif kind == "at":
            self.last_true = op[1]
            self.car = self.tp_xy(op[1])
            if self.phase == "SOLVING":
                self.solve_done.add(op[1])
        elif kind == "log":
            self.on_log(op[1])

    def on_log(self, text):
        word, _, rest = text.partition(" ")
        if word != "MAP":
            self.log.append(text)
            self.log = self.log[-LOG_LINES:]
        if word == "NODE":
            m = re.match(r"^NODE (\d+) \((-?\d+),(-?\d+)\) exits=([NESW]*)", text)
            if m:
                i, x, y, exits = int(m[1]), int(m[2]), int(m[3]), m[4]
                tag = "S" if i == 0 else ("E" if " END" in text else self.nodes.get(i, {}).get("tag", "-"))
                if tag == "E":
                    self.end_found = True
                self.nodes[i] = {"pos": (x, y), "exits": exits, "tag": tag}
                if i != self.cur and self.phase == "TRAINING":
                    self.edges.add(tuple(sorted((self.cur, i))))
                if self.phase == "TRAINING":
                    self.cur = i
        elif word == "MAP":
            kind, *f = rest.split()
            if kind == "BEGIN":
                self.map_nodes, self.map_edges, self.map_path = {}, [], []
            elif kind == "N":
                self.map_nodes[int(f[0])] = {"pos": (int(f[1]), int(f[2])), "exits": f[3], "tag": f[4]}
            elif kind == "E":
                self.map_edges.append((int(f[0]), int(f[1])))
            elif kind == "P":
                self.map_path += [int(x) for x in f]
            elif kind == "END":
                self.log.append("map received: %d nodes, path through nodes" % len(self.map_nodes))
                self.log.append("  " + "-".join(str(i) for i in self.map_path))
                self.log = self.log[-LOG_LINES:]
                # the final map from the car (exact), blue = shortest path
                self.nodes = {i: dict(n) for i, n in self.map_nodes.items()}
                for i, n in self.nodes.items():
                    n["exits"] = ""
                self.edges = {tuple(sorted(e)) for e in self.map_edges}
                self.best_ids = self.map_path
        elif word == "STEP":
            pass

    # ---- drawing ----
    def draw(self, ax_map, ax_log, frame):
        for op in self.frames[frame]:
            self.apply(op)

        ax = ax_map
        ax.clear()
        ax.set_aspect("equal", adjustable="datalim")

        if self.show_maze:
            for a, b in self.te:
                xa, ya = self.tp_xy(a)
                xb, yb = self.tp_xy(b)
                ax.plot([xa, xb], [ya, yb], color="#e5e7eb", linewidth=9, zorder=0, solid_capstyle="round")

        on_best = set(zip(self.best_ids, self.best_ids[1:])) | set(zip(self.best_ids[1:], self.best_ids))

        for i, n in self.nodes.items():
            x, y = to_plot(*n["pos"])
            for d in n["exits"]:
                dx, dy = DIRS[d]
                ax.plot([x, x + dx * STUB], [y, y + dy * STUB], color="#d1d5db", linewidth=2, zorder=1)

        for a, b in self.edges:
            if a not in self.nodes or b not in self.nodes:
                continue
            xa, ya = to_plot(*self.nodes[a]["pos"])
            xb, yb = to_plot(*self.nodes[b]["pos"])
            best = (a, b) in on_best
            ax.plot([xa, xb], [ya, yb], color="#2563eb" if best else "#374151",
                    linewidth=6 if best else 2.5, zorder=2, solid_capstyle="round")

        for i, n in self.nodes.items():
            x, y = to_plot(*n["pos"])
            color = {"S": "#16a34a", "E": "#dc2626"}.get(n["tag"], "#111827")
            ax.scatter([x], [y], s=190 if n["tag"] != "-" else 55, color=color, zorder=3)
            label = {"S": "START", "E": "END"}.get(n["tag"], str(i))
            ax.annotate(label, (x, y), textcoords="offset points", xytext=(7, 7), fontsize=9, zorder=4)

        cx, cy = self.car
        ax.scatter([cx], [cy], s=260, facecolors="#f97316", edgecolors="#7c2d12", linewidths=2, zorder=5, marker="o")

        ax.invert_yaxis()
        ax.margins(0.12)
        ax.grid(alpha=0.25)
        ax.set_xticks([])
        ax.set_yticks([])
        status = {"TRAINING": "exploring every branch", "SOLVING": "driving the shortest path",
                  "DONE": "finished"}[self.phase]
        ax.set_title(f"SIMULATION - {self.phase}: {status}   ({len(self.nodes)} nodes mapped)", fontsize=12, color="#b91c1c")

        ax_log.clear()
        ax_log.axis("off")
        ax_log.set_title("messages from the car (simulated)", fontsize=10, loc="left")
        for k, line in enumerate(self.log):
            ax_log.text(0, 1 - k / (LOG_LINES + 0.5), line[:70], family="monospace", fontsize=7.6,
                        va="top", transform=ax_log.transAxes,
                        color="#065f46" if line.startswith(("MAZE EXPLORED", "SOLVE_DONE", "TRAIN_DONE")) else "#111827")


def main():
    ap = argparse.ArgumentParser(description="simulated training + solving with a live map (no robot)")
    ap.add_argument("--speed", type=float, default=1.0, help="playback speed, 2 = twice as fast")
    ap.add_argument("--show-maze", action="store_true", help="draw the real maze lines underneath")
    ap.add_argument("--video", help="save as .mp4 (needs ffmpeg) instead of opening a window")
    ap.add_argument("--png", help="save only the final picture")
    ap.add_argument("--events", default=str(EVENTS), help="recording to play")
    args = ap.parse_args()

    if args.video or args.png:
        matplotlib.use("Agg")
    elif sys.platform == "darwin":
        matplotlib.use("macosx")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    tp, te, events = load(pathlib.Path(args.events))
    show = Show(tp, te, events, args.speed, args.show_maze)

    fig = plt.figure(figsize=(13, 7.2))
    ax_map = fig.add_axes([0.03, 0.05, 0.60, 0.88])
    ax_log = fig.add_axes([0.66, 0.05, 0.33, 0.88])
    fig.canvas.manager.set_window_title("LineBot - SIMULATION") if hasattr(fig.canvas, "manager") and fig.canvas.manager else None

    n = len(show.frames)

    if args.png:
        for k in range(n):
            for op in show.frames[k]:
                show.apply(op)
        show.frames = [[]]
        show.draw(ax_map, ax_log, 0)
        fig.savefig(args.png, dpi=130)
        print("saved", args.png)
        return

    anim = FuncAnimation(fig, lambda k: show.draw(ax_map, ax_log, k), frames=n,
                         interval=1000 / FPS, repeat=False)
    if args.video:
        anim.save(args.video, writer="ffmpeg", fps=FPS, dpi=100)
        print("saved", args.video)
    else:
        plt.show()


if __name__ == "__main__":
    main()
