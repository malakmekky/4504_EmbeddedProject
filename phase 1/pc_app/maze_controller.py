#!/usr/bin/env python3
"""
PC controller for the maze robot (ECNG 4504, phase 1).

Connects to the robot over BLE, sends commands, shows live progress,
and logs every message to pc_app/logs/.

    python maze_controller.py              # find "LineBot" and connect
    python maze_controller.py --name Foo   # different device name

Commands at the prompt:
    train   map the whole maze, robot sends back the map + shortest path
    resume  keep training with the map the robot already has
    solve   run the shortest path
    stop    stop the motors now
    path    ask the robot for the stored path
    status  ask the robot what it is doing
    forget  erase the saved path + map (new maze, or starting from the other circle)
    quit    disconnect and exit
"""

import argparse
import asyncio
import datetime
import json
import pathlib
import subprocess
import sys
import traceback

from bleak import BleakClient, BleakScanner

CMD_UUID = "7a1e0002-3c2b-4d8e-9f10-2b6c5d4e3f21"
STATUS_UUID = "7a1e0003-3c2b-4d8e-9f10-2b6c5d4e3f21"

HERE = pathlib.Path(__file__).resolve().parent
LOG_DIR = HERE / "logs"
PATH_FILE = HERE / "last_path.json"

MOVE_NAMES = {"L": "LEFT", "S": "STRAIGHT", "R": "RIGHT", "B": "BACK"}
ARROWS = {"L": "←", "S": "↑", "R": "→", "B": "↓"}

COMMANDS = {
    "t": "TRAIN", "train": "TRAIN",
    "r": "RESUME", "resume": "RESUME",
    "s": "SOLVE", "solve": "SOLVE",
    "x": "STOP", "stop": "STOP",
    "p": "PATH", "path": "PATH",
    "?": "STATUS", "status": "STATUS",
    "f": "FORGET", "forget": "FORGET",
}


def now():
    return datetime.datetime.now().strftime("%H:%M:%S.%f")[:-3]


def describe(path):
    """'RSL' -> 'RIGHT → STRAIGHT → LEFT'"""
    return "  ".join(f"{ARROWS.get(m, m)} {MOVE_NAMES.get(m, m)}" for m in path) or "(empty)"


def draw_map(nodes, edges, path_ids):
    """Draw the maze map the robot built. Returns the PNG path, or None without matplotlib."""
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        return None

    fig, ax = plt.subplots(figsize=(7, 7))
    on_path = set(zip(path_ids, path_ids[1:])) | set(zip(path_ids[1:], path_ids))

    for a, b, length in edges:
        (xa, ya), (xb, yb) = nodes[a]["pos"], nodes[b]["pos"]
        best = (a, b) in on_path
        ax.plot([xa, xb], [ya, yb], color="#2563eb" if best else "#9ca3af",
                linewidth=5 if best else 2, zorder=1)
        ax.annotate(f"{length / 1000:.1f}s", ((xa + xb) / 2, (ya + yb) / 2),
                    fontsize=7, color="#6b7280", ha="center", va="center",
                    bbox=dict(boxstyle="round,pad=0.15", fc="white", ec="none"))

    for i, n in nodes.items():
        x, y = n["pos"]
        color = {"S": "#16a34a", "E": "#dc2626"}.get(n["tag"], "#111827")
        ax.scatter([x], [y], s=160 if n["tag"] != "-" else 60, color=color, zorder=2)
        label = {"S": "START", "E": "END"}.get(n["tag"], str(i))
        ax.annotate(label, (x, y), textcoords="offset points", xytext=(6, 6), fontsize=9)

    ax.set_aspect("equal")
    ax.set_title("Maze map from training (blue = shortest path)")
    ax.set_xlabel("x (ms of driving)")
    ax.set_ylabel("y (ms of driving)")
    ax.grid(alpha=0.3)

    out = LOG_DIR / f"map_{datetime.datetime.now():%Y%m%d_%H%M%S}.png"
    fig.savefig(out, dpi=130, bbox_inches="tight")
    plt.close(fig)
    return out


class RobotLink:
    """Turns BLE notifications into lines and reacts to them."""

    def __init__(self, log_file):
        self.buffer = ""
        self.log = log_file
        self.raw_path = ""
        self.best_path = ""
        self.map_nodes = {}
        self.map_edges = []
        self.map_path = []

    def on_notify(self, _char, data: bytearray):
        # lines come in pieces, wait for the '\n'
        self.buffer += data.decode(errors="replace")
        while "\n" in self.buffer:
            line, self.buffer = self.buffer.split("\n", 1)
            line = line.strip()
            if line:
                self.handle(line)

    def handle(self, line):
        self.log.write(f"{now()}  {line}\n")
        self.log.flush()

        if line.startswith("@"):
            self.handle_at(line)       # map / position lines: logged, not printed
            return

        word, _, rest = line.partition(" ")

        if word == "STEP":
            # "STEP 3/7 R" -> progress bar
            frac, _, move = rest.partition(" ")
            done, total = (int(x) for x in frac.split("/"))
            bar = "#" * done + "-" * (total - done)
            print(f"\r[{now()}] SOLVING [{bar}] {done}/{total}  {ARROWS.get(move, '')} {MOVE_NAMES.get(move, move)}")

        elif word == "NODE":
            print(f"[{now()}] TRAINING  node {rest}")
            # "NODE 7 (x,y) exits=S END -> B" = found the end circle (first time only)
            if " END -> " in rest:
                node_id, _, after = rest.partition(" ")
                pos = after.split()[0].strip("()")
                print(f"\n[{now()}] ************  END CIRCLE FOUND (node {node_id} at {pos})  ************\n")

        elif word == "MAP":
            self.handle_map(rest)

        elif word == "PATH":
            kind, _, path = rest.partition(" ")
            if kind == "RAW":
                self.raw_path = path
                print(f"[{now()}] explored path : {path or '(empty)'}")
            elif kind == "BEST":
                self.best_path = path
                print(f"[{now()}] shortest path : {path or '(empty)'}")
                print(f"           {describe(path)}")
                self.save_path()

        elif word in ("TRAIN_DONE", "SOLVE_DONE"):
            print(f"\n[{now()}] *** {word.replace('_', ' ')}  {rest} ***\n")

        elif word in ("ERR", "WARN"):
            print(f"[{now()}] !! {line}")

        else:
            print(f"[{now()}] {line}")

    def handle_at(self, line):
        # @C clear, @N,id,x,y,exits,flags,visits, @E,a,dir,b,len, @R,node,dir,...,node, @F,reason
        kind, *f = line[1:].split(",")
        try:
            if kind == "C":
                self.map_nodes, self.map_edges, self.map_path = {}, [], []
            elif kind == "N":
                i, x, y, exits, flags = (int(v) for v in f[:5])
                tag = "S" if flags & 2 else "E" if flags & 4 else "-"
                self.map_nodes[i] = {"pos": (x, y), "tag": tag,
                                     "exits": "".join(c for k, c in enumerate("NESW") if exits >> k & 1)}
            elif kind == "E":
                a, _, b, length = (int(v) for v in f[:4])
                self.map_edges = [e for e in self.map_edges if {e[0], e[1]} != {a, b}] + [(a, b, length)]
            elif kind == "R":
                self.map_path = [int(v) for v in f[0::2]]
                self.handle_map("END")
                return
            elif kind == "F":
                print(f"[{now()}] !! FAULT {','.join(f)}")
                return
            else:
                return                 # @P position, @T edge: log only
            self.map_updated()
        except (ValueError, IndexError):
            pass                       # line cut short over BLE

    def map_updated(self):
        pass                           # the live app redraws here

    def handle_map(self, rest):
        kind, *f = rest.split()
        if kind == "BEGIN":
            self.map_nodes, self.map_edges, self.map_path = {}, [], []
        elif kind == "N":       # N id x y exits tag
            self.map_nodes[int(f[0])] = {"pos": (int(f[1]), int(f[2])), "exits": f[3], "tag": f[4]}
        elif kind == "E":       # E a b length
            self.map_edges.append((int(f[0]), int(f[1]), int(f[2])))
        elif kind == "P":       # P id id id ...
            self.map_path += [int(x) for x in f]
        elif kind == "END":
            print(f"[{now()}] map: {len(self.map_nodes)} nodes, {len(self.map_edges)} edges, "
                  f"shortest path through nodes {self.map_path}")
            self.save_path()
            png = draw_map(self.map_nodes, self.map_edges, self.map_path)
            if png is None:
                print("           (pip install matplotlib to get a picture of the map)")
            else:
                print(f"           map saved to {png}")
                if sys.platform == "darwin":
                    subprocess.Popen(["open", str(png)])

    def save_path(self):
        PATH_FILE.write_text(json.dumps({
            "time": datetime.datetime.now().isoformat(timespec="seconds"),
            "explored": self.raw_path,
            "shortest": self.best_path,
            "map": {
                "nodes": {str(k): v for k, v in self.map_nodes.items()},
                "edges": self.map_edges,
                "shortest_nodes": self.map_path,
            },
        }, indent=2))


async def ainput(prompt=""):
    return await asyncio.get_running_loop().run_in_executor(None, input, prompt)


async def find_robot(name):
    print(f"Scanning for '{name}' ...")
    device = await BleakScanner.find_device_by_name(name, timeout=10.0)
    if device is None:
        print("Robot not found. Is it powered on and not connected to another device?")
    return device


async def session(device, link):
    disconnected = asyncio.Event()

    async with BleakClient(
        device,
        disconnected_callback=lambda _c: disconnected.set(),
        timeout=30.0,                                  # windows can be slow to list services
        winrt={"use_cached_services": False},          # dont trust windows' old cache
    ) as client:
        print(f"Connected to {device.name} ({device.address})")
        await client.start_notify(STATUS_UUID, link.on_notify)
        print("Commands: train | resume | solve | stop | path | status | forget | quit\n")

        while not disconnected.is_set():
            prompt_task = asyncio.create_task(ainput())
            lost_task = asyncio.create_task(disconnected.wait())
            done, _ = await asyncio.wait({prompt_task, lost_task}, return_when=asyncio.FIRST_COMPLETED)

            if lost_task in done:
                print("\nConnection lost.")
                return True          # reconnect

            lost_task.cancel()
            text = prompt_task.result().strip().lower()

            if text in ("q", "quit", "exit"):
                await client.write_gatt_char(CMD_UUID, b"STOP", response=True)
                return False

            if not text:
                continue

            cmd = COMMANDS.get(text)
            if cmd is None:
                print("Unknown command. Use: train | resume | solve | stop | path | status | forget | quit")
                continue

            await client.write_gatt_char(CMD_UUID, cmd.encode(), response=True)
            link.log.write(f"{now()}  >> {cmd}\n")

    return True


async def main():
    parser = argparse.ArgumentParser(description="BLE controller for the maze robot")
    parser.add_argument("--name", default="LineBot", help="BLE name of the robot")
    args = parser.parse_args()

    LOG_DIR.mkdir(exist_ok=True)
    log_path = LOG_DIR / f"run_{datetime.datetime.now():%Y%m%d_%H%M%S}.log"

    with open(log_path, "w") as log_file:
        print(f"Logging to {log_path}")
        link = RobotLink(log_file)

        while True:
            device = await find_robot(args.name)
            if device is None:
                answer = await ainput("Try again? [Y/n] ")
                if answer.strip().lower() == "n":
                    return
                continue

            try:
                if not await session(device, link):
                    return
            except Exception as e:  # noqa: BLE001 - dont crash, just reconnect
                print(f"BLE error: {e!r}"); traceback.print_exc()

            print("Reconnecting ...")


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        sys.exit(0)
