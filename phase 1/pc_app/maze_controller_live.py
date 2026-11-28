#!/usr/bin/env python3
"""
maze_controller_live.py - live map version (v1.39: works on Windows, macOS and Linux)

same as maze_controller.py (same commands, same logs) but it also opens a window
that draws the map live while the car is training:
  - every NODE line from the car adds the node and the line it just drove
  - grey stubs = exits the car saw but hasn't driven yet
  - orange dot = where the car is now
  - when training is done the shortest path is drawn in blue

    Mac:      .venv/bin/python maze_controller_live.py
    Windows:  .\\.venv\\Scripts\\python maze_controller_live.py
"""

import asyncio
import datetime
import re
import sys
import traceback

import matplotlib
matplotlib.use("macosx" if sys.platform == "darwin" else "TkAgg")
import matplotlib.pyplot as plt

import maze_controller as mc

# "NODE 7 (-1970,4686) exits=NES END -> B explore"
NODE_RE = re.compile(r"^(\d+) \((-?\d+),(-?\d+)\) exits=([NESW]*)")
DIRS = {"N": (0, 1), "E": (1, 0), "S": (0, -1), "W": (-1, 0)}
STUB = 250   # length of the unexplored exit stubs (ms)


class LiveMap:
    def __init__(self):
        plt.ion()
        self.fig, self.ax = plt.subplots(figsize=(7, 7))
        self.fig.canvas.manager.set_window_title("LineBot live map")
        self.reset()

    def reset(self):
        self.nodes = {0: {"pos": (0, 0), "exits": "N", "tag": "S"}}   # start circle
        self.edges = set()
        self.cur = 0
        self.best = []
        self.dirty = True

    def node(self, line_rest):
        m = NODE_RE.match(line_rest)
        if not m:
            return
        i, x, y, exits = int(m[1]), int(m[2]), int(m[3]), m[4]
        tag = "S" if i == 0 else ("E" if " END" in line_rest else self.nodes.get(i, {}).get("tag", "-"))
        self.nodes[i] = {"pos": (x, y), "exits": exits, "tag": tag}
        if i != self.cur:
            self.edges.add(tuple(sorted((self.cur, i))))
        self.cur = i
        self.dirty = True

    def final(self, nodes, edges, path):
        # the full map from the car after training (more exact than what we drew live)
        self.nodes = {i: dict(n) for i, n in nodes.items()}
        self.edges = {tuple(sorted((a, b))) for a, b, _ in edges}
        self.best = path
        self.dirty = True

    def draw(self):
        if not self.dirty:
            return
        self.dirty = False
        ax = self.ax
        ax.clear()
        on_best = set(zip(self.best, self.best[1:])) | set(zip(self.best[1:], self.best))

        # exits not driven yet
        for i, n in self.nodes.items():
            x, y = n["pos"]
            for d in n["exits"]:
                dx, dy = DIRS[d]
                ax.plot([x, x + dx * STUB], [y, y + dy * STUB], color="#d1d5db", linewidth=2, zorder=0)

        for a, b in self.edges:
            if a not in self.nodes or b not in self.nodes:
                continue
            (xa, ya), (xb, yb) = self.nodes[a]["pos"], self.nodes[b]["pos"]
            best = (a, b) in on_best
            ax.plot([xa, xb], [ya, yb], color="#2563eb" if best else "#374151",
                    linewidth=5 if best else 2.5, zorder=1)

        for i, n in self.nodes.items():
            x, y = n["pos"]
            color = {"S": "#16a34a", "E": "#dc2626"}.get(n["tag"], "#111827")
            ax.scatter([x], [y], s=140 if n["tag"] != "-" else 50, color=color, zorder=2)
            label = {"S": "START", "E": "END"}.get(n["tag"], str(i))
            ax.annotate(label, (x, y), textcoords="offset points", xytext=(6, 6), fontsize=9)

        if self.cur in self.nodes:
            x, y = self.nodes[self.cur]["pos"]
            ax.scatter([x], [y], s=320, facecolors="none", edgecolors="#f97316", linewidths=3, zorder=3)

        ax.set_aspect("equal", adjustable="datalim")
        ax.margins(0.15)
        ax.grid(alpha=0.3)
        ax.set_title(f"live map: {len(self.nodes)} nodes, {len(self.edges)} lines"
                     + ("  (blue = shortest path)" if self.best else ""))
        self.fig.canvas.draw_idle()

    def save(self):
        out = mc.LOG_DIR / f"livemap_{datetime.datetime.now():%Y%m%d_%H%M%S}.png"
        self.fig.savefig(out, dpi=130, bbox_inches="tight")
        return out


class LiveLink(mc.RobotLink):
    def __init__(self, log_file, live):
        super().__init__(log_file)
        self.live = live

    def handle(self, line):
        word, _, rest = line.partition(" ")
        if word == "RUN" and rest.startswith("TRAIN"):
            self.live.reset()
        elif word == "FORGOTTEN":
            self.live.reset()
        elif word == "NODE":
            self.live.node(rest)

        if line == "MAP END" or line.startswith("@R"):
            # same as the normal app but draw in the live window instead of a separate png
            if line.startswith("@R"):          # @R,node,dir,node,...,node = shortest route
                self.map_path = [int(v) for v in line[3:].split(",")[0::2] if v.isdigit()]
            self.log.write(f"{mc.now()}  {line}\n")
            self.log.flush()
            print(f"[{mc.now()}] map: {len(self.map_nodes)} nodes, {len(self.map_edges)} edges, "
                  f"shortest path through nodes {self.map_path}")
            self.save_path()
            self.live.final(self.map_nodes, self.map_edges, self.map_path)
            self.live.draw()
            print(f"           map saved to {self.live.save()}")
            return

        super().handle(line)

    def map_updated(self):
        # '@N' / '@E' lines: draw the map the robot has so far
        self.live.nodes = {i: dict(n) for i, n in self.map_nodes.items()}
        self.live.edges = {tuple(sorted((a, b))) for a, b, _ in self.map_edges}
        self.live.dirty = True


if sys.platform == "win32":
    # windows: the event loop cant watch stdin (no add_reader), so ONE background thread
    # reads the keyboard and hands the lines to the event loop through a queue. the thread
    # never touches the map window, that stays on the main thread
    import threading
    _queue = None

    def _stdin_reader(loop, q):
        while True:
            line = sys.stdin.readline()
            loop.call_soon_threadsafe(q.put_nowait, line if line else "quit")   # ctrl+Z = quit
            if not line:
                break

    async def ainput(prompt=""):
        global _queue
        print(prompt, end="", flush=True)
        if _queue is None:
            loop = asyncio.get_running_loop()
            _queue = asyncio.Queue()
            threading.Thread(target=_stdin_reader, args=(loop, _queue), daemon=True).start()
        return await _queue.get()

else:
    async def ainput(prompt=""):
        # macOS / linux: the normal app reads the keyboard with input() in a thread, but with
        # the map window open that makes macOS kill python (window code off the main thread).
        # read stdin from the event loop instead
        print(prompt, end="", flush=True)
        loop = asyncio.get_running_loop()
        fut = loop.create_future()

        def ready():
            line = sys.stdin.readline()
            loop.remove_reader(sys.stdin)
            if not fut.done():
                fut.set_result(line if line else "quit")   # ctrl+D = quit

        loop.add_reader(sys.stdin, ready)
        return await fut


mc.ainput = ainput   # session() and the retry prompt use this one now


async def keep_window_alive(live):
    # matplotlib needs the main thread to redraw, so poke it every 100 ms
    while True:
        live.draw()
        live.fig.canvas.flush_events()
        await asyncio.sleep(0.1)


async def main():
    mc.LOG_DIR.mkdir(exist_ok=True)
    log_path = mc.LOG_DIR / f"run_{datetime.datetime.now():%Y%m%d_%H%M%S}.log"
    live = LiveMap()
    plt.show(block=False)
    redraw = asyncio.create_task(keep_window_alive(live))

    with open(log_path, "w") as log_file:
        print(f"Logging to {log_path}")
        link = LiveLink(log_file, live)

        while True:
            device = await mc.find_robot("LineBot")
            if device is None:
                answer = await mc.ainput("Try again? [Y/n] ")
                if answer.strip().lower() == "n":
                    break
                continue
            try:
                if not await mc.session(device, link):
                    break
            except Exception as e:  # noqa: BLE001 - dont crash, just reconnect
                print(f"BLE error: {e!r}"); traceback.print_exc()
            print("Reconnecting ...")

    redraw.cancel()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        sys.exit(0)
