import math
import random
import time
import heapq
import tkinter as tk
from dataclasses import dataclass
from collections import deque

CELL = 10
GRID_W = 88
GRID_H = 62
SIDEBAR_W = 280
WINDOW_W = GRID_W * CELL + SIDEBAR_W
WINDOW_H = GRID_H * CELL
UNKNOWN = -1
FREE = 0
WALL = 1


@dataclass
class Robot:
    x: float
    y: float
    theta: float
    speed: float = 0.075
    turn_rate: float = 0.085


@dataclass
class Survivor:
    x: int
    y: int
    discovered: bool = False
    rescued: bool = False


class RescueRoverSim:
    def __init__(self, root):
        self.root = root
        self.root.title("Rescue Rover Frontier Explorer")
        self.root.resizable(False, False)

        self.canvas = tk.Canvas(root, width=WINDOW_W, height=WINDOW_H, bg="#080a10", highlightthickness=0)
        self.canvas.pack()

        self.running = True
        self.show_lidar = True
        self.show_path = True
        self.show_truth = False
        self.last_plan_t = 0.0
        self.plan_interval = 0.7
        self.tick_ms = 24

        self.world = []
        self.known = []
        self.robot = Robot(5.5, 5.5, 0.0)
        self.base = (5, 5)
        self.path = []
        self.goal = None
        self.goal_kind = "BOOT"
        self.survivors = []
        self.battery = 100.0
        self.distance = 0.0
        self.cells_seen = 0
        self.lidar_rays = []
        self.mission_log = deque(maxlen=8)
        self.seed = random.randint(1000, 9999)

        self.generate_new_world()
        self.bind_keys()
        self.loop()

    def bind_keys(self):
        self.root.bind("<space>", lambda e: self.toggle_pause())
        self.root.bind("r", lambda e: self.generate_new_world())
        self.root.bind("l", lambda e: self.toggle_lidar())
        self.root.bind("p", lambda e: self.toggle_path())
        self.root.bind("t", lambda e: self.toggle_truth())
        self.root.bind("+", lambda e: self.adjust_speed(1.2))
        self.root.bind("-", lambda e: self.adjust_speed(0.8))

    def log(self, text):
        stamp = time.strftime("%H:%M:%S")
        self.mission_log.appendleft(f"[{stamp}] {text}")

    def generate_new_world(self):
        random.seed(self.seed)
        self.world = [[FREE for _ in range(GRID_W)] for _ in range(GRID_H)]
        self.known = [[UNKNOWN for _ in range(GRID_W)] for _ in range(GRID_H)]

        for x in range(GRID_W):
            self.world[0][x] = WALL
            self.world[GRID_H - 1][x] = WALL
        for y in range(GRID_H):
            self.world[y][0] = WALL
            self.world[y][GRID_W - 1] = WALL

        self.add_warehouse_shelves()
        self.add_rubble_blocks()
        self.add_inner_walls()
        self.carve_start_zone()

        self.robot = Robot(5.5, 5.5, random.uniform(-0.5, 0.5))
        self.base = (5, 5)
        self.path = []
        self.goal = None
        self.goal_kind = "BOOT"
        self.battery = 100.0
        self.distance = 0.0
        self.cells_seen = 0
        self.lidar_rays = []
        self.survivors = self.place_survivors(7)
        self.mission_log.clear()
        self.log(f"New collapsed-lab map generated. Seed {self.seed}.")
        self.scan()
        self.plan_next_goal(force=True)
        self.seed = random.randint(1000, 9999)

    def add_warehouse_shelves(self):
        for y in range(12, GRID_H - 9, 9):
            for x in range(17, GRID_W - 12, 18):
                if random.random() < 0.82:
                    w = random.randint(8, 12)
                    h = random.randint(2, 3)
                    self.rect(x, y, w, h)

    def add_rubble_blocks(self):
        for _ in range(34):
            x = random.randint(12, GRID_W - 10)
            y = random.randint(8, GRID_H - 8)
            w = random.randint(2, 7)
            h = random.randint(2, 6)
            if abs(x - 5) + abs(y - 5) > 18:
                self.rect(x, y, w, h)

    def add_inner_walls(self):
        for _ in range(13):
            if random.random() < 0.5:
                y = random.randint(10, GRID_H - 10)
                x1 = random.randint(10, GRID_W - 24)
                length = random.randint(10, 25)
                gap = random.randint(3, max(4, length - 4))
                for i in range(length):
                    if gap <= i <= gap + 2:
                        continue
                    self.set_wall(x1 + i, y)
            else:
                x = random.randint(13, GRID_W - 13)
                y1 = random.randint(8, GRID_H - 22)
                length = random.randint(10, 22)
                gap = random.randint(3, max(4, length - 4))
                for i in range(length):
                    if gap <= i <= gap + 2:
                        continue
                    self.set_wall(x, y1 + i)

    def rect(self, x, y, w, h):
        for yy in range(y, min(GRID_H - 1, y + h)):
            for xx in range(x, min(GRID_W - 1, x + w)):
                self.set_wall(xx, yy)

    def set_wall(self, x, y):
        if 0 <= x < GRID_W and 0 <= y < GRID_H:
            self.world[y][x] = WALL

    def carve_start_zone(self):
        for y in range(1, 12):
            for x in range(1, 14):
                self.world[y][x] = FREE
        for y in range(3, 8):
            for x in range(11, 19):
                self.world[y][x] = FREE

    def place_survivors(self, count):
        survivors = []
        attempts = 0
        while len(survivors) < count and attempts < 3000:
            attempts += 1
            x = random.randint(12, GRID_W - 5)
            y = random.randint(8, GRID_H - 5)
            if self.world[y][x] == FREE and abs(x - self.base[0]) + abs(y - self.base[1]) > 26:
                if all(abs(x - s.x) + abs(y - s.y) > 10 for s in survivors):
                    survivors.append(Survivor(x, y))
        return survivors

    def toggle_pause(self):
        self.running = not self.running
        self.log("Simulation paused." if not self.running else "Simulation resumed.")

    def toggle_lidar(self):
        self.show_lidar = not self.show_lidar

    def toggle_path(self):
        self.show_path = not self.show_path

    def toggle_truth(self):
        self.show_truth = not self.show_truth
        self.log("Truth map overlay enabled." if self.show_truth else "Truth map overlay disabled.")

    def adjust_speed(self, factor):
        self.robot.speed = max(0.025, min(0.20, self.robot.speed * factor))
        self.log(f"Rover speed set to {self.robot.speed:.3f} cells/tick.")

    def loop(self):
        if self.running:
            self.update_sim()
        self.draw()
        self.root.after(self.tick_ms, self.loop)

    def update_sim(self):
        self.scan()
        self.update_battery()
        self.update_survivor_status()

        now = time.time()
        if now - self.last_plan_t > self.plan_interval:
            self.plan_next_goal()
            self.last_plan_t = now

        self.follow_path()

    def update_battery(self):
        bx, by = self.base
        if math.hypot(self.robot.x - (bx + 0.5), self.robot.y - (by + 0.5)) < 1.5:
            self.battery = min(100.0, self.battery + 0.45)
        else:
            self.battery = max(0.0, self.battery - 0.018)

    def update_survivor_status(self):
        for s in self.survivors:
            dist = math.hypot(self.robot.x - (s.x + 0.5), self.robot.y - (s.y + 0.5))
            if s.discovered and not s.rescued and dist < 1.25:
                s.rescued = True
                self.log(f"Survivor rescued at ({s.x}, {s.y}).")
                self.path = []
                self.goal = None

    def scan(self):
        self.lidar_rays.clear()
        rx, ry = self.robot.x, self.robot.y
        max_range = 15.0
        ray_count = 96
        seen_now = set()

        for i in range(ray_count):
            a = self.robot.theta + (i / ray_count) * math.tau
            hit = self.cast_ray(rx, ry, a, max_range, seen_now)
            self.lidar_rays.append((rx, ry, hit[0], hit[1], hit[2]))

        old_seen = self.cells_seen
        self.cells_seen = sum(1 for row in self.known for v in row if v != UNKNOWN)
        if old_seen == 0 and self.cells_seen > 0:
            self.log("Initial lidar sweep complete.")

    def cast_ray(self, rx, ry, angle, max_range, seen_now):
        step = 0.18
        dist = 0.0
        last_x, last_y = rx, ry
        while dist <= max_range:
            px = rx + math.cos(angle) * dist
            py = ry + math.sin(angle) * dist
            gx, gy = int(px), int(py)
            if not (0 <= gx < GRID_W and 0 <= gy < GRID_H):
                return last_x, last_y, True

            last_x, last_y = px, py
            seen_now.add((gx, gy))

            if self.world[gy][gx] == WALL:
                self.known[gy][gx] = WALL
                return px, py, True

            self.known[gy][gx] = FREE
            self.detect_survivors_near(px, py)
            dist += step
        return last_x, last_y, False

    def detect_survivors_near(self, px, py):
        for s in self.survivors:
            if not s.discovered and math.hypot(px - (s.x + 0.5), py - (s.y + 0.5)) < 0.62:
                s.discovered = True
                self.log(f"Heat signature found at ({s.x}, {s.y}).")

    def plan_next_goal(self, force=False):
        if self.battery < 21 and not self.near_base():
            if self.goal_kind != "RETURN_BASE" or force:
                self.set_path_to(self.base, "RETURN_BASE")
            return

        target_survivor = self.closest_discovered_unrescued_survivor()
        if target_survivor is not None:
            target = (target_survivor.x, target_survivor.y)
            if self.goal != target or self.goal_kind != "RESCUE" or force:
                self.set_path_to(target, "RESCUE")
            return

        if self.goal_kind in ("EXPLORE", "BOOT") and self.path and not force:
            return

        frontier_goal = self.choose_frontier_goal()
        if frontier_goal:
            self.set_path_to(frontier_goal, "EXPLORE")
        elif not self.path:
            self.goal_kind = "DONE"
            self.goal = None

    def near_base(self):
        bx, by = self.base
        return math.hypot(self.robot.x - (bx + 0.5), self.robot.y - (by + 0.5)) < 1.3

    def closest_discovered_unrescued_survivor(self):
        candidates = [s for s in self.survivors if s.discovered and not s.rescued]
        if not candidates:
            return None
        return min(candidates, key=lambda s: math.hypot(self.robot.x - s.x, self.robot.y - s.y))

    def set_path_to(self, target, kind):
        start = (int(self.robot.x), int(self.robot.y))
        path = self.astar(start, target)
        if path:
            self.path = path[1:]
            self.goal = target
            self.goal_kind = kind
            if kind == "RETURN_BASE":
                self.log("Battery low. Returning to base.")
            elif kind == "RESCUE":
                self.log(f"Planning rescue route to {target}.")
            elif kind == "EXPLORE":
                self.log(f"Planning frontier exploration to {target}.")
        else:
            if kind != "EXPLORE":
                self.log(f"No safe known path to {target} yet.")
            self.path = []

    def choose_frontier_goal(self):
        frontiers = self.find_frontier_clusters()
        if not frontiers:
            return None

        start = (int(self.robot.x), int(self.robot.y))
        best = None
        best_score = -10**9

        for cluster in frontiers[:80]:
            cx = sum(p[0] for p in cluster) / len(cluster)
            cy = sum(p[1] for p in cluster) / len(cluster)
            rep = min(cluster, key=lambda p: (p[0] - cx) ** 2 + (p[1] - cy) ** 2)
            path = self.astar(start, rep, max_expansions=3500)
            if not path:
                continue
            dist = len(path)
            info_gain = len(cluster)
            score = info_gain * 2.4 - dist * 0.55 + random.random() * 2.0
            if score > best_score:
                best_score = score
                best = rep

        return best

    def find_frontier_clusters(self):
        frontier = set()
        for y in range(1, GRID_H - 1):
            for x in range(1, GRID_W - 1):
                if self.known[y][x] == FREE and self.has_unknown_neighbor(x, y):
                    frontier.add((x, y))

        clusters = []
        while frontier:
            start = frontier.pop()
            q = deque([start])
            cluster = [start]
            while q:
                x, y = q.popleft()
                for nx, ny in self.neighbors4(x, y):
                    if (nx, ny) in frontier:
                        frontier.remove((nx, ny))
                        q.append((nx, ny))
                        cluster.append((nx, ny))
            if len(cluster) >= 3:
                clusters.append(cluster)

        clusters.sort(key=len, reverse=True)
        return clusters

    def has_unknown_neighbor(self, x, y):
        for nx, ny in self.neighbors8(x, y):
            if self.known[ny][nx] == UNKNOWN:
                return True
        return False

    def astar(self, start, goal, max_expansions=9000):
        if not self.passable_known(goal[0], goal[1]) and goal != self.base:
            return None

        open_heap = []
        heapq.heappush(open_heap, (0, start))
        came = {}
        g = {start: 0}
        expansions = 0

        while open_heap and expansions < max_expansions:
            _, current = heapq.heappop(open_heap)
            expansions += 1

            if current == goal:
                return self.reconstruct_path(came, current)

            for nb in self.neighbors4(current[0], current[1]):
                nx, ny = nb
                if not self.passable_known(nx, ny) and nb != goal:
                    continue
                tentative = g[current] + 1
                if tentative < g.get(nb, 10**9):
                    came[nb] = current
                    g[nb] = tentative
                    f = tentative + self.heuristic(nb, goal)
                    heapq.heappush(open_heap, (f, nb))

        return None

    def reconstruct_path(self, came, current):
        path = [current]
        while current in came:
            current = came[current]
            path.append(current)
        path.reverse()
        return path

    def passable_known(self, x, y):
        if not (0 <= x < GRID_W and 0 <= y < GRID_H):
            return False
        if self.known[y][x] != FREE:
            return False
        return self.world[y][x] == FREE

    def heuristic(self, a, b):
        return abs(a[0] - b[0]) + abs(a[1] - b[1])

    def neighbors4(self, x, y):
        for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nx, ny = x + dx, y + dy
            if 0 <= nx < GRID_W and 0 <= ny < GRID_H:
                yield nx, ny

    def neighbors8(self, x, y):
        for dy in (-1, 0, 1):
            for dx in (-1, 0, 1):
                if dx == 0 and dy == 0:
                    continue
                nx, ny = x + dx, y + dy
                if 0 <= nx < GRID_W and 0 <= ny < GRID_H:
                    yield nx, ny

    def follow_path(self):
        if self.battery <= 0.5:
            return
        if not self.path:
            return

        tx, ty = self.path[0]
        target_x = tx + 0.5
        target_y = ty + 0.5
        dx = target_x - self.robot.x
        dy = target_y - self.robot.y
        dist = math.hypot(dx, dy)

        if dist < 0.22:
            self.path.pop(0)
            return

        desired = math.atan2(dy, dx)
        err = self.angle_diff(desired, self.robot.theta)
        self.robot.theta = self.wrap_angle(self.robot.theta + max(-self.robot.turn_rate, min(self.robot.turn_rate, err)))

        if abs(err) < 0.9:
            step = self.robot.speed * max(0.20, 1.0 - abs(err) / 0.9)
            nx = self.robot.x + math.cos(self.robot.theta) * step
            ny = self.robot.y + math.sin(self.robot.theta) * step
            if self.robot_can_move_to(nx, ny):
                self.distance += math.hypot(nx - self.robot.x, ny - self.robot.y)
                self.robot.x = nx
                self.robot.y = ny
                self.battery = max(0.0, self.battery - step * 0.09)
            else:
                self.log("Unexpected collision risk. Replanning.")
                self.path = []

    def robot_can_move_to(self, x, y):
        gx, gy = int(x), int(y)
        radius = 0.34
        checks = [
            (x, y),
            (x + radius, y),
            (x - radius, y),
            (x, y + radius),
            (x, y - radius),
        ]
        for px, py in checks:
            cx, cy = int(px), int(py)
            if not (0 <= cx < GRID_W and 0 <= cy < GRID_H):
                return False
            if self.world[cy][cx] == WALL:
                return False
        return True

    def angle_diff(self, a, b):
        return (a - b + math.pi) % math.tau - math.pi

    def wrap_angle(self, a):
        return (a + math.pi) % math.tau - math.pi

    def draw(self):
        self.canvas.delete("all")
        self.draw_map()
        if self.show_lidar:
            self.draw_lidar()
        if self.show_path:
            self.draw_path()
        self.draw_survivors()
        self.draw_robot()
        self.draw_sidebar()

    def draw_map(self):
        for y in range(GRID_H):
            for x in range(GRID_W):
                px = x * CELL
                py = y * CELL
                known_value = self.known[y][x]

                if known_value == UNKNOWN:
                    color = "#10131d"
                    if self.show_truth and self.world[y][x] == WALL:
                        color = "#241a21"
                elif known_value == FREE:
                    color = "#1b2230"
                else:
                    color = "#728096"

                self.canvas.create_rectangle(px, py, px + CELL, py + CELL, fill=color, outline="")

        bx, by = self.base
        self.canvas.create_rectangle(
            bx * CELL,
            by * CELL,
            (bx + 1) * CELL,
            (by + 1) * CELL,
            fill="#2dd4bf",
            outline="#e6fffb",
            width=2,
        )

    def draw_lidar(self):
        for rx, ry, hx, hy, hit in self.lidar_rays[::2]:
            color = "#334155" if not hit else "#475569"
            self.canvas.create_line(rx * CELL, ry * CELL, hx * CELL, hy * CELL, fill=color)

    def draw_path(self):
        if len(self.path) < 2:
            return
        points = []
        for x, y in self.path:
            points.extend([(x + 0.5) * CELL, (y + 0.5) * CELL])
        color = "#38bdf8"
        if self.goal_kind == "RETURN_BASE":
            color = "#fbbf24"
        elif self.goal_kind == "RESCUE":
            color = "#fb7185"
        self.canvas.create_line(*points, fill=color, width=3, smooth=True)

    def draw_survivors(self):
        for s in self.survivors:
            if not s.discovered and not self.show_truth:
                continue
            cx = (s.x + 0.5) * CELL
            cy = (s.y + 0.5) * CELL
            r = 5
            if s.rescued:
                fill = "#22c55e"
                outline = "#dcfce7"
            elif s.discovered:
                fill = "#f43f5e"
                outline = "#ffe4e6"
            else:
                fill = "#7f1d1d"
                outline = "#450a0a"
            self.canvas.create_oval(cx - r, cy - r, cx + r, cy + r, fill=fill, outline=outline, width=2)

    def draw_robot(self):
        x = self.robot.x * CELL
        y = self.robot.y * CELL
        r = 8
        self.canvas.create_oval(x - r, y - r, x + r, y + r, fill="#e2e8f0", outline="#38bdf8", width=3)
        hx = x + math.cos(self.robot.theta) * 14
        hy = y + math.sin(self.robot.theta) * 14
        self.canvas.create_line(x, y, hx, hy, fill="#0f172a", width=4)
        self.canvas.create_line(x, y, hx, hy, fill="#38bdf8", width=2)

    def draw_sidebar(self):
        sx = GRID_W * CELL
        self.canvas.create_rectangle(sx, 0, WINDOW_W, WINDOW_H, fill="#070b13", outline="")
        self.text(sx + 18, 22, "Rescue Rover", 20, "#f8fafc", "bold")
        self.text(sx + 18, 50, "Frontier exploration + lidar mapping", 10, "#94a3b8")

        rescued = sum(1 for s in self.survivors if s.rescued)
        discovered = sum(1 for s in self.survivors if s.discovered)
        coverage = self.cells_seen / (GRID_W * GRID_H) * 100

        self.panel(sx + 14, 78, 250, 188)
        self.metric(sx + 28, 98, "Mode", self.goal_kind)
        self.metric(sx + 28, 126, "Battery", f"{self.battery:05.1f}%")
        self.battery_bar(sx + 112, 131, 130, 12, self.battery)
        self.metric(sx + 28, 154, "Map seen", f"{coverage:05.1f}%")
        self.metric(sx + 28, 182, "Survivors", f"{rescued}/{len(self.survivors)} rescued")
        self.metric(sx + 28, 210, "Signals", f"{discovered}/{len(self.survivors)} found")
        self.metric(sx + 28, 238, "Distance", f"{self.distance:06.1f} cells")

        self.panel(sx + 14, 286, 250, 130)
        self.text(sx + 28, 306, "Controls", 13, "#e2e8f0", "bold")
        controls = [
            "Space  pause/resume",
            "R      new generated map",
            "L      lidar rays on/off",
            "P      planned path on/off",
            "T      truth overlay on/off",
            "+/-    rover speed",
        ]
        for i, line in enumerate(controls):
            self.text(sx + 28, 330 + i * 16, line, 9, "#a8b3c7")

        self.panel(sx + 14, 436, 250, 178)
        self.text(sx + 28, 456, "Mission log", 13, "#e2e8f0", "bold")
        for i, item in enumerate(self.mission_log):
            self.text(sx + 28, 480 + i * 14, item[:36], 8, "#9ca3af")

        status = "PAUSED" if not self.running else "RUNNING"
        color = "#fbbf24" if not self.running else "#22c55e"
        self.canvas.create_rectangle(sx + 18, WINDOW_H - 42, sx + 264, WINDOW_H - 18, fill="#111827", outline="#1f2937")
        self.text(sx + 34, WINDOW_H - 35, status, 10, color, "bold")
        self.text(sx + 108, WINDOW_H - 35, f"Robot ({self.robot.x:.1f}, {self.robot.y:.1f})", 9, "#94a3b8")

    def panel(self, x, y, w, h):
        self.canvas.create_rectangle(x, y, x + w, y + h, fill="#0f172a", outline="#1e293b", width=1)

    def metric(self, x, y, label, value):
        self.text(x, y, label, 9, "#64748b")
        self.text(x + 84, y, value, 10, "#e2e8f0", "bold")

    def battery_bar(self, x, y, w, h, pct):
        self.canvas.create_rectangle(x, y, x + w, y + h, fill="#1f2937", outline="#334155")
        fill_w = max(0, min(w, w * pct / 100.0))
        color = "#22c55e" if pct >= 45 else "#fbbf24" if pct >= 20 else "#ef4444"
        self.canvas.create_rectangle(x, y, x + fill_w, y + h, fill=color, outline="")

    def text(self, x, y, text, size, color, weight="normal"):
        self.canvas.create_text(
            x,
            y,
            text=text,
            anchor="nw",
            fill=color,
            font=("DejaVu Sans", size, weight),
        )


if __name__ == "__main__":
    root = tk.Tk()
    app = RescueRoverSim(root)
    root.mainloop()
