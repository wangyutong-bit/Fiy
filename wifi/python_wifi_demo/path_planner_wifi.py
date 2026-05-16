#!/usr/bin/env python
# coding=utf-8

import argparse
import csv
import heapq
import json
import math
import os
import re
import sys
import threading
import time
from typing import Dict, Iterable, List, Optional, Sequence, Tuple

CURRENT_DIR = os.path.dirname(os.path.abspath(__file__))
if CURRENT_DIR not in sys.path:
    sys.path.insert(0, CURRENT_DIR)

from datalink_wifi import datalink

MAX_GRID_CELLS = 200000


class Waypoint:
    def __init__(self, x: float, y: float, alt: float, yaw: Optional[float] = None, hold: float = 0.0):
        self.x = x
        self.y = y
        self.alt = alt
        self.yaw = yaw
        self.hold = hold


class LocalState:
    def __init__(self, x: float, y: float, alt: float, yaw: float):
        self.x = x
        self.y = y
        self.alt = alt
        self.yaw = yaw


ManualStep = Tuple[str, float, float, float, float, bool]

MANUAL_DIRECTION_ALIASES = {
    "front": (1.0, 0.0, 0.0),
    "forward": (1.0, 0.0, 0.0),
    "fwd": (1.0, 0.0, 0.0),
    "f": (1.0, 0.0, 0.0),
    "w": (1.0, 0.0, 0.0),
    "前": (1.0, 0.0, 0.0),
    "前进": (1.0, 0.0, 0.0),
    "back": (-1.0, 0.0, 0.0),
    "backward": (-1.0, 0.0, 0.0),
    "b": (-1.0, 0.0, 0.0),
    "s": (-1.0, 0.0, 0.0),
    "后": (-1.0, 0.0, 0.0),
    "后退": (-1.0, 0.0, 0.0),
    "left": (0.0, -1.0, 0.0),
    "l": (0.0, -1.0, 0.0),
    "a": (0.0, -1.0, 0.0),
    "左": (0.0, -1.0, 0.0),
    "right": (0.0, 1.0, 0.0),
    "r": (0.0, 1.0, 0.0),
    "d": (0.0, 1.0, 0.0),
    "右": (0.0, 1.0, 0.0),
    "up": (0.0, 0.0, 1.0),
    "u": (0.0, 0.0, 1.0),
    "上": (0.0, 0.0, 1.0),
    "升": (0.0, 0.0, 1.0),
    "上升": (0.0, 0.0, 1.0),
    "down": (0.0, 0.0, -1.0),
    "dn": (0.0, 0.0, -1.0),
    "下": (0.0, 0.0, -1.0),
    "降": (0.0, 0.0, -1.0),
    "下降": (0.0, 0.0, -1.0),
}

MANUAL_ALTITUDE_SET_ALIASES = {"alt", "altitude", "height", "z", "高", "高度"}
MANUAL_DONE_WORDS = {"", "done", "finish", "end", "ok", "q", "quit", "完成", "结束", "起飞"}
MANUAL_STEP_PATTERN = re.compile(
    r"^\s*([^\d\s,，;；:=]+)\s*[:=,，]?\s*([+-]?(?:\d+(?:\.\d*)?|\.\d+))\s*(?:m|meter|meters|米)?\s*$",
    re.IGNORECASE,
)
MANUAL_STEP_REVERSED_PATTERN = re.compile(
    r"^\s*([+-]?(?:\d+(?:\.\d*)?|\.\d+))\s*(?:m|meter|meters|米)?\s*([^\d\s,，;；:=]+)\s*$",
    re.IGNORECASE,
)


def clamp(value: float, low: float, high: float) -> float:
    return max(low, min(high, value))


def normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def finite_float(value, name: str) -> float:
    if isinstance(value, bool):
        raise ValueError("{} must be a finite number".format(name))
    result = float(value)
    if not math.isfinite(result):
        raise ValueError("{} must be a finite number".format(name))
    return result


def integer_value(value, name: str) -> int:
    number = finite_float(value, name)
    if not number.is_integer():
        raise ValueError("{} must be an integer".format(name))
    return int(number)


def parse_relative_flag(value) -> bool:
    if isinstance(value, bool):
        return value
    if isinstance(value, (int, float)):
        number = finite_float(value, "relative")
        if number in (0.0, 1.0):
            return bool(number)
    if isinstance(value, str):
        normalized = value.strip().lower()
        if normalized in ("true", "1", "yes", "y"):
            return True
        if normalized in ("false", "0", "no", "n"):
            return False
    raise ValueError("relative must be a boolean")


def waypoint_from_mapping(data: Dict, default_alt: float, default_hold: float) -> Waypoint:
    if "x" not in data or "y" not in data:
        raise ValueError("Waypoint mapping must contain x and y")

    yaw = None
    if data.get("yaw_deg") not in (None, ""):
        yaw = math.radians(finite_float(data["yaw_deg"], "waypoint yaw_deg"))
    elif data.get("yaw") not in (None, ""):
        yaw = finite_float(data["yaw"], "waypoint yaw")
    elif data.get("yaw_rad") not in (None, ""):
        yaw = finite_float(data["yaw_rad"], "waypoint yaw_rad")

    return Waypoint(
        x=finite_float(data["x"], "waypoint x"),
        y=finite_float(data["y"], "waypoint y"),
        alt=finite_float(data.get("alt", default_alt), "waypoint alt"),
        yaw=yaw,
        hold=finite_float(data.get("hold", default_hold), "waypoint hold"),
    )


def waypoint_from_sequence(row: Sequence, default_alt: float, default_hold: float) -> Waypoint:
    if len(row) < 2:
        raise ValueError("Waypoint rows must contain at least x,y")

    yaw = None
    if len(row) >= 4 and row[3] != "":
        yaw = math.radians(finite_float(row[3], "waypoint yaw_deg"))

    return Waypoint(
        x=finite_float(row[0], "waypoint x"),
        y=finite_float(row[1], "waypoint y"),
        alt=finite_float(row[2], "waypoint alt") if len(row) >= 3 and row[2] != "" else default_alt,
        yaw=yaw,
        hold=finite_float(row[4], "waypoint hold") if len(row) >= 5 and row[4] != "" else default_hold,
    )


def waypoint_from_item(item, default_alt: float, default_hold: float) -> Waypoint:
    if isinstance(item, dict):
        return waypoint_from_mapping(item, default_alt, default_hold)
    return waypoint_from_sequence(item, default_alt, default_hold)


def parse_xy(values, name: str) -> Tuple[float, float]:
    if len(values) != 2:
        raise ValueError("{} must contain exactly two numbers".format(name))
    return finite_float(values[0], "{} x".format(name)), finite_float(values[1], "{} y".format(name))


def manual_plan_requested(args) -> bool:
    return bool(args.manual_plan or args.manual_steps is not None)


def split_manual_step_text(text: str) -> List[str]:
    parts = re.split(r"[;,，；\n]+", text)
    return [part.strip() for part in parts if part.strip()]


def parse_manual_step(text: str) -> ManualStep:
    match = MANUAL_STEP_PATTERN.match(text)
    if match:
        direction_text = match.group(1)
        distance_text = match.group(2)
    else:
        match = MANUAL_STEP_REVERSED_PATTERN.match(text)
        if not match:
            raise ValueError("Manual step must look like '前 1', '上 0.3', '高度 0.5', or '1m left'")
        distance_text = match.group(1)
        direction_text = match.group(2)

    direction_key = direction_text.lower()
    set_altitude = direction_key in MANUAL_ALTITUDE_SET_ALIASES
    if direction_key not in MANUAL_DIRECTION_ALIASES and not set_altitude:
        raise ValueError(
            "Unknown direction '{}'. Use 前/后/左/右/上/下/高度 or forward/back/left/right/up/down/alt".format(
                direction_text
            )
        )

    distance = finite_float(distance_text, "manual step distance")
    if set_altitude:
        if distance < 0.0:
            raise ValueError("Manual altitude must not be negative")
        return direction_text, distance, 0.0, 0.0, 0.0, True

    if distance <= 0.0:
        raise ValueError("Manual step distance must be greater than 0")

    dx, dy, dz = MANUAL_DIRECTION_ALIASES[direction_key]
    return direction_text, distance, dx, dy, dz, False


def parse_manual_steps_text(text: str) -> List[ManualStep]:
    parts = split_manual_step_text(text)
    if not parts:
        raise ValueError("Manual path has no steps")
    return [parse_manual_step(part) for part in parts]


def read_manual_steps() -> List[ManualStep]:
    print("规划输入：前 1 / 后 0.5 / 左 1 / 右 1 / 上 0.3 / 高度 0.5")
    print("可一行输入多步：前 1,右 0.5,高度 0.3。空行结束。")

    steps: List[ManualStep] = []
    while True:
        line = input("规划 {:02d}> ".format(len(steps) + 1)).strip()
        if line.lower() in MANUAL_DONE_WORDS:
            break

        try:
            new_steps = parse_manual_steps_text(line)
        except ValueError as exc:
            print("输入无效:", exc)
            continue

        steps.extend(new_steps)
        print("已添加 {} 步。".format(len(new_steps)))

    if not steps:
        raise ValueError("Manual path has no steps")
    return steps


def load_csv_waypoints(path: str, default_alt: float, default_hold: float) -> List[Waypoint]:
    with open(path, newline="", encoding="utf-8") as handle:
        rows = [[cell.strip() for cell in row] for row in csv.reader(handle)]

    rows = [row for row in rows if row and not row[0].strip().startswith("#")]
    if not rows:
        raise ValueError("CSV waypoint file is empty")

    header = [value.strip().lower() for value in rows[0]]
    if "x" in header and "y" in header:
        waypoints = []
        for raw in rows[1:]:
            item = {header[index]: raw[index] for index in range(min(len(header), len(raw)))}
            waypoints.append(waypoint_from_mapping(item, default_alt, default_hold))
        return waypoints

    return [waypoint_from_sequence(row, default_alt, default_hold) for row in rows]


def load_route(path: str, default_alt: float, default_hold: float, clearance: float) -> Tuple[List[Waypoint], bool]:
    extension = os.path.splitext(path)[1].lower()
    if extension == ".csv":
        return load_csv_waypoints(path, default_alt, default_hold), True

    with open(path, encoding="utf-8") as handle:
        data = json.load(handle)

    relative = parse_relative_flag(data.get("relative", True))
    if "waypoints" in data:
        return (
            [waypoint_from_item(item, default_alt, default_hold) for item in data["waypoints"]],
            relative,
        )

    if "goal" in data:
        return plan_grid_route(data, default_alt, default_hold, clearance), relative

    raise ValueError("JSON route must contain either waypoints or goal")


def make_square_path(size: float, altitude: float, hold: float) -> List[Waypoint]:
    return [
        Waypoint(size, 0.0, altitude, hold=hold),
        Waypoint(size, size, altitude, hold=hold),
        Waypoint(0.0, size, altitude, hold=hold),
        Waypoint(0.0, 0.0, altitude, hold=hold),
    ]


def make_line_path(goal_x: float, goal_y: float, altitude: float, hold: float) -> List[Waypoint]:
    return [Waypoint(goal_x, goal_y, altitude, hold=hold)]


def make_manual_path(steps: Sequence[ManualStep], hold: float) -> List[Waypoint]:
    x = 0.0
    y = 0.0
    z = 0.0
    waypoints = []
    for _, distance, dx, dy, dz, set_altitude in steps:
        if set_altitude:
            z = distance
        else:
            x += dx * distance
            y += dy * distance
            z += dz * distance
        waypoints.append(Waypoint(x, y, z, yaw=0.0, hold=hold))
    return waypoints


def plan_grid_route(data: Dict, default_alt: float, default_hold: float, default_clearance: float) -> List[Waypoint]:
    resolution = finite_float(data.get("resolution", 0.25), "resolution")
    clearance = finite_float(data.get("clearance", default_clearance), "clearance")
    altitude = finite_float(data.get("alt", default_alt), "grid altitude")
    hold = finite_float(data.get("hold", default_hold), "grid hold")
    start = parse_xy(data.get("start", [0.0, 0.0]), "start")
    goal = parse_xy(data["goal"], "goal")
    obstacles = data.get("obstacles", [])

    if resolution <= 0.0:
        raise ValueError("resolution must be greater than zero")
    if clearance < 0.0:
        raise ValueError("clearance must not be negative")

    if "bounds" in data:
        if len(data["bounds"]) != 4:
            raise ValueError("bounds must be [min_x, min_y, max_x, max_y]")
        min_x, min_y, max_x, max_y = [
            finite_float(value, "bounds {}".format(index + 1)) for index, value in enumerate(data["bounds"])
        ]
        if min_x >= max_x or min_y >= max_y:
            raise ValueError("bounds must be [min_x, min_y, max_x, max_y]")
    else:
        width = integer_value(data.get("width", 40), "width")
        height = integer_value(data.get("height", 40), "height")
        if width <= 0 or height <= 0:
            raise ValueError("width and height must be greater than zero")
        origin = data.get("origin", [-width * resolution / 2.0, -height * resolution / 2.0])
        min_x, min_y = parse_xy(origin, "origin")
        max_x = min_x + width * resolution
        max_y = min_y + height * resolution

    grid_width = int(math.floor((max_x - min_x) / resolution)) + 1
    grid_height = int(math.floor((max_y - min_y) / resolution)) + 1
    if grid_width * grid_height > MAX_GRID_CELLS:
        raise ValueError("Grid has too many cells; reduce bounds/width/height or increase resolution")

    def to_cell(point: Tuple[float, float]) -> Tuple[int, int]:
        return (
            int(round((point[0] - min_x) / resolution)),
            int(round((point[1] - min_y) / resolution)),
        )

    def to_world(cell: Tuple[int, int]) -> Tuple[float, float]:
        return min_x + cell[0] * resolution, min_y + cell[1] * resolution

    def in_bounds(cell: Tuple[int, int]) -> bool:
        return 0 <= cell[0] < grid_width and 0 <= cell[1] < grid_height

    def blocked(point: Tuple[float, float]) -> bool:
        x, y = point
        for obstacle in obstacles:
            if isinstance(obstacle, dict):
                obstacle_type = obstacle.get("type")
                rect_keys = {"min_x", "min_y", "max_x", "max_y"}
                if obstacle_type == "rect" or rect_keys.issubset(obstacle):
                    missing = rect_keys.difference(obstacle)
                    if missing:
                        raise ValueError("Rect obstacle is missing: {}".format(", ".join(sorted(missing))))
                    ox0 = finite_float(obstacle["min_x"], "rect obstacle min_x") - clearance
                    oy0 = finite_float(obstacle["min_y"], "rect obstacle min_y") - clearance
                    ox1 = finite_float(obstacle["max_x"], "rect obstacle max_x") + clearance
                    oy1 = finite_float(obstacle["max_y"], "rect obstacle max_y") + clearance
                    if ox0 > ox1 or oy0 > oy1:
                        raise ValueError("Rect obstacle min values must not exceed max values")
                    if ox0 <= x <= ox1 and oy0 <= y <= oy1:
                        return True
                else:
                    if "x" not in obstacle or "y" not in obstacle:
                        raise ValueError("Circle obstacle dictionaries must contain x and y")
                    radius = finite_float(obstacle.get("radius", obstacle.get("r", 0.0)), "circle obstacle radius")
                    if radius < 0.0:
                        raise ValueError("circle obstacle radius must not be negative")
                    radius += clearance
                    obstacle_x = finite_float(obstacle["x"], "circle obstacle x")
                    obstacle_y = finite_float(obstacle["y"], "circle obstacle y")
                    if math.hypot(x - obstacle_x, y - obstacle_y) <= radius:
                        return True
            else:
                if len(obstacle) < 2:
                    raise ValueError("Obstacle sequences must contain x,y or x,y,radius")
                radius = finite_float(obstacle[2], "obstacle radius") if len(obstacle) >= 3 else 0.0
                if radius < 0.0:
                    raise ValueError("obstacle radius must not be negative")
                radius += clearance
                obstacle_x = finite_float(obstacle[0], "obstacle x")
                obstacle_y = finite_float(obstacle[1], "obstacle y")
                if math.hypot(x - obstacle_x, y - obstacle_y) <= radius:
                    return True
        return False

    start_cell = to_cell(start)
    goal_cell = to_cell(goal)
    if not in_bounds(start_cell) or not in_bounds(goal_cell):
        raise ValueError("Grid start or goal is outside bounds")
    if blocked(start) or blocked(goal):
        raise ValueError("Grid start or goal is inside an obstacle")

    cells = astar(start_cell, goal_cell, in_bounds, lambda cell: blocked(to_world(cell)), resolution)
    simplified = simplify_cells(cells)

    waypoints = []
    for index, cell in enumerate(simplified[1:], start=1):
        x, y = goal if index == len(simplified) - 1 else to_world(cell)
        waypoints.append(Waypoint(x, y, altitude, hold=hold))
    return waypoints


def astar(
    start: Tuple[int, int],
    goal: Tuple[int, int],
    in_bounds,
    is_blocked,
    resolution: float,
) -> List[Tuple[int, int]]:
    moves = [
        (-1, 0, 1.0),
        (1, 0, 1.0),
        (0, -1, 1.0),
        (0, 1, 1.0),
        (-1, -1, math.sqrt(2.0)),
        (-1, 1, math.sqrt(2.0)),
        (1, -1, math.sqrt(2.0)),
        (1, 1, math.sqrt(2.0)),
    ]

    frontier: List[Tuple[float, Tuple[int, int]]] = [(0.0, start)]
    came_from: Dict[Tuple[int, int], Optional[Tuple[int, int]]] = {start: None}
    cost_so_far: Dict[Tuple[int, int], float] = {start: 0.0}

    while frontier:
        _, current = heapq.heappop(frontier)
        if current == goal:
            break

        for dx, dy, step_cost in moves:
            neighbor = (current[0] + dx, current[1] + dy)
            if not in_bounds(neighbor) or is_blocked(neighbor):
                continue
            if dx != 0 and dy != 0:
                side_x = (current[0] + dx, current[1])
                side_y = (current[0], current[1] + dy)
                if is_blocked(side_x) or is_blocked(side_y):
                    continue
            new_cost = cost_so_far[current] + step_cost * resolution
            if neighbor not in cost_so_far or new_cost < cost_so_far[neighbor]:
                cost_so_far[neighbor] = new_cost
                priority = new_cost + math.hypot(goal[0] - neighbor[0], goal[1] - neighbor[1]) * resolution
                heapq.heappush(frontier, (priority, neighbor))
                came_from[neighbor] = current

    if goal not in came_from:
        raise ValueError("No grid path found")

    path: List[Tuple[int, int]] = []
    current_cell: Optional[Tuple[int, int]] = goal
    while current_cell is not None:
        path.append(current_cell)
        current_cell = came_from[current_cell]
    path.reverse()
    return path


def simplify_cells(cells: List[Tuple[int, int]]) -> List[Tuple[int, int]]:
    if len(cells) <= 2:
        return cells

    simplified = [cells[0]]
    previous_direction = None
    for index in range(1, len(cells)):
        current_direction = (
            cells[index][0] - cells[index - 1][0],
            cells[index][1] - cells[index - 1][1],
        )
        if previous_direction is not None and current_direction != previous_direction:
            simplified.append(cells[index - 1])
        previous_direction = current_direction
    simplified.append(cells[-1])
    return simplified


def body_to_world_offset(x: float, y: float, yaw: float) -> Tuple[float, float]:
    return x * math.cos(yaw) - y * math.sin(yaw), x * math.sin(yaw) + y * math.cos(yaw)


def materialize_path(
    waypoints: Iterable[Waypoint],
    home: LocalState,
    relative: bool,
    body_relative: bool = False,
) -> List[Waypoint]:
    if not relative:
        return list(waypoints)

    materialized = []
    for waypoint in waypoints:
        if body_relative:
            dx, dy = body_to_world_offset(waypoint.x, waypoint.y, home.yaw)
            yaw = None if waypoint.yaw is None else normalize_angle(home.yaw + waypoint.yaw)
            alt = home.alt + waypoint.alt
        else:
            dx = waypoint.x
            dy = waypoint.y
            yaw = waypoint.yaw
            alt = waypoint.alt

        materialized.append(Waypoint(home.x + dx, home.y + dy, alt, yaw, waypoint.hold))
    return materialized


def validate_path(waypoints: Sequence[Waypoint], home: LocalState, max_radius: float, max_alt: float) -> None:
    if not waypoints:
        raise ValueError("Path has no waypoints")

    for name, value in (
        ("home x", home.x),
        ("home y", home.y),
        ("home altitude", home.alt),
        ("home yaw", home.yaw),
        ("max radius", max_radius),
        ("max altitude", max_alt),
    ):
        finite_float(value, name)

    for index, waypoint in enumerate(waypoints, start=1):
        for name, value in (
            ("waypoint {} x".format(index), waypoint.x),
            ("waypoint {} y".format(index), waypoint.y),
            ("waypoint {} altitude".format(index), waypoint.alt),
            ("waypoint {} hold".format(index), waypoint.hold),
        ):
            finite_float(value, name)
        if waypoint.yaw is not None:
            finite_float(waypoint.yaw, "waypoint {} yaw".format(index))
        if waypoint.hold < 0.0:
            raise ValueError("Waypoint {} hold {:.2f} s must not be negative".format(index, waypoint.hold))

        radius = math.hypot(waypoint.x - home.x, waypoint.y - home.y)
        if radius > max_radius:
            raise ValueError(
                "Waypoint {} is {:.2f} m from home, above --max-radius {:.2f} m".format(
                    index, radius, max_radius
                )
            )
        if waypoint.alt < 0.0 or waypoint.alt > max_alt:
            raise ValueError(
                "Waypoint {} altitude {:.2f} m is outside 0..{:.2f} m".format(
                    index, waypoint.alt, max_alt
                )
            )


class WiFiPathRunner:
    def __init__(self):
        self.link = datalink()
        self.reader_thread = None
        self.heartbeat_thread = None
        self.heartbeat_running = False
        if hasattr(self.link, "show_heartbeat"):
            self.link.show_heartbeat = False

    def start(self) -> None:
        print("Connecting to {}:{} ...".format(self.link.host_addr[0], self.link.host_addr[1]))
        self.link.socket_tcp.connect(self.link.host_addr)
        self.link.socket_tcp.settimeout(1)

        self.reader_thread = threading.Thread(target=self.link.drone)
        self.reader_thread.daemon = True
        self.reader_thread.start()

        if not self.link.mav_ready.wait(timeout=5):
            raise RuntimeError("MAVLink initialization timeout")

        self.heartbeat_running = True
        self.heartbeat_thread = threading.Thread(target=self._heartbeat_loop)
        self.heartbeat_thread.daemon = True
        self.heartbeat_thread.start()

    def _heartbeat_loop(self) -> None:
        while self.heartbeat_running and self.link.running:
            try:
                self.link.send_heartbeat()
            except Exception as exc:
                print("Heartbeat send error:", exc)
            time.sleep(1)

    def close(self) -> None:
        self.heartbeat_running = False
        self.link.stop()
        if self.heartbeat_thread is not None:
            self.heartbeat_thread.join(timeout=2)
        if self.reader_thread is not None:
            self.reader_thread.join(timeout=2)

    def state(self) -> LocalState:
        with self.link.state_lock:
            return LocalState(self.link.pos_x, self.link.pos_y, self.link.relative_alt, self.link.att_yaw)

    def wait_for_pose(self, timeout_s: float) -> None:
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            if self.link.has_pose():
                return
            time.sleep(0.1)
        raise RuntimeError("Timed out waiting for a fresh local position/yaw source")

    def wait_for_altitude(self, target_alt: float, acceptance: float, timeout_s: float) -> None:
        if timeout_s <= 0.0:
            return

        deadline = time.time() + timeout_s
        last_print = 0.0
        while time.time() < deadline:
            state = self.state()
            error = target_alt - state.alt
            if abs(error) <= acceptance:
                print("Takeoff altitude reached: {:.2f} m".format(state.alt))
                return

            now = time.time()
            if now - last_print >= 1.0:
                print("Waiting for takeoff altitude: current={:.2f} m target={:.2f} m".format(state.alt, target_alt))
                last_print = now
            time.sleep(0.1)

        raise RuntimeError("Timed out waiting for takeoff altitude {:.2f} m".format(target_alt))

    def wait_for_control_ready(self, timeout_s: float) -> None:
        deadline = time.time() + timeout_s
        last_reason = None
        while time.time() < deadline:
            ready, reason = self.link.prearm_ready()
            if ready:
                return
            if reason != last_reason:
                print("Waiting for control readiness:", reason)
                last_reason = reason
            time.sleep(0.5)
        raise RuntimeError("Timed out waiting for control readiness: {}".format(last_reason))

    def set_and_confirm_control_mode(self, args, armed: bool) -> None:
        if args.control_mode == "none":
            return
        self.link.set_control_mode(args.control_mode, armed=armed)
        self.link.wait_control_mode(args.control_mode, armed=armed, timeout_s=args.mode_timeout)

    def fly_path(self, waypoints: Sequence[Waypoint], args) -> None:
        for index, waypoint in enumerate(waypoints, start=1):
            self.fly_to_waypoint(waypoint, index, len(waypoints), args)
            if waypoint.hold > 0:
                self.hold_waypoint(waypoint, waypoint.hold, args)

    def fly_to_waypoint(self, waypoint: Waypoint, index: int, total: int, args) -> None:
        start = self.state()
        leg_distance = max(math.hypot(waypoint.x - start.x, waypoint.y - start.y), abs(waypoint.alt - start.alt))
        deadline = time.time() + max(args.min_leg_timeout, leg_distance * args.timeout_per_meter)
        last_print = 0.0

        while time.time() < deadline:
            state = self.state()
            dx = waypoint.x - state.x
            dy = waypoint.y - state.y
            distance = math.hypot(dx, dy)
            alt_error = waypoint.alt - state.alt

            if distance <= args.acceptance and abs(alt_error) <= args.alt_acceptance:
                print("Reached waypoint {}/{}".format(index, total))
                return

            yaw_target = waypoint.yaw
            if yaw_target is None:
                yaw_target = math.atan2(dy, dx) if distance > 0.05 else state.yaw

            xy_step = min(args.speed * args.period, distance)
            if distance > 0.0:
                global_dx = dx / distance * xy_step
                global_dy = dy / distance * xy_step
            else:
                global_dx = 0.0
                global_dy = 0.0

            body_dx = global_dx * math.cos(state.yaw) + global_dy * math.sin(state.yaw)
            body_dy = -global_dx * math.sin(state.yaw) + global_dy * math.cos(state.yaw)
            alt_step = clamp(alt_error, -args.climb_rate * args.period, args.climb_rate * args.period)
            yaw_step = normalize_angle(yaw_target - state.yaw)

            if not self.link.set_pose(body_dx, body_dy, alt_step, yaw_step):
                raise RuntimeError("Position setpoint was rejected at waypoint {}".format(index))

            now = time.time()
            if now - last_print >= 1.0:
                print(
                    "Waypoint {}/{} error: xy={:.2f} m alt={:.2f} m".format(
                        index, total, distance, alt_error
                    )
                )
                last_print = now
            time.sleep(args.period)

        raise RuntimeError("Waypoint {} timeout".format(index))

    def hold_waypoint(self, waypoint: Waypoint, hold_s: float, args) -> None:
        end_time = time.time() + hold_s
        while time.time() < end_time:
            state = self.state()
            dx = waypoint.x - state.x
            dy = waypoint.y - state.y
            distance = math.hypot(dx, dy)
            xy_step = min(args.speed * args.period, distance)
            if distance > 0.0:
                global_dx = dx / distance * xy_step
                global_dy = dy / distance * xy_step
            else:
                global_dx = 0.0
                global_dy = 0.0
            body_dx = global_dx * math.cos(state.yaw) + global_dy * math.sin(state.yaw)
            body_dy = -global_dx * math.sin(state.yaw) + global_dy * math.cos(state.yaw)
            yaw_target = waypoint.yaw if waypoint.yaw is not None else state.yaw
            alt_step = clamp(waypoint.alt - state.alt, -args.climb_rate * args.period, args.climb_rate * args.period)
            if not self.link.set_pose(body_dx, body_dy, alt_step, normalize_angle(yaw_target - state.yaw)):
                raise RuntimeError("Position hold setpoint was rejected")
            time.sleep(args.period)


def print_path(waypoints: Sequence[Waypoint], title: str) -> None:
    print(title)
    for index, waypoint in enumerate(waypoints, start=1):
        yaw_text = "auto" if waypoint.yaw is None else "{:.1f} deg".format(math.degrees(waypoint.yaw))
        print(
            "  {:02d}: x={:.2f} y={:.2f} alt={:.2f} yaw={} hold={:.1f}s".format(
                index, waypoint.x, waypoint.y, waypoint.alt, yaw_text, waypoint.hold
            )
        )


def build_manual_plan(args) -> List[Waypoint]:
    if args.manual_steps:
        steps = parse_manual_steps_text(args.manual_steps)
    else:
        steps = read_manual_steps()
    return make_manual_path(steps, args.hold)


def build_relative_plan(args) -> Tuple[List[Waypoint], bool, bool]:
    body_relative = False
    if manual_plan_requested(args):
        waypoints = build_manual_plan(args)
        relative = True
        body_relative = True
    elif args.route:
        waypoints, relative = load_route(args.route, args.alt, args.hold, args.clearance)
    elif args.pattern == "line":
        if args.goal is None:
            raise ValueError("--pattern line requires --goal X Y")
        waypoints = make_line_path(args.goal[0], args.goal[1], args.alt, args.hold)
        relative = True
    else:
        waypoints = make_square_path(args.size, args.alt, args.hold)
        relative = True

    if args.relative is not None:
        relative = args.relative
    return waypoints, relative, body_relative


def read_simple_command(prompt: str, allowed: Sequence[str]) -> str:
    allowed_set = set(allowed)
    while True:
        command = input(prompt).strip().lower()
        if command in allowed_set:
            return command
        print("请输入: {}".format("/".join(allowed)))


def parse_args(argv: Sequence[str]):
    parser = argparse.ArgumentParser(
        description="Plan and follow a local XY waypoint path through datalink_wifi.py.",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=(
            "Examples:\n"
            "  python path_planner_wifi.py --pattern square --size 1.0\n"
            "  python path_planner_wifi.py --simple\n"
            "  python path_planner_wifi.py --pattern square --size 1.0 --execute --arm --takeoff --land\n"
            "  python path_planner_wifi.py --manual-plan --execute --arm --takeoff --land\n"
            "  python path_planner_wifi.py --manual-steps \"前 1,上 0.3,右 0.5,高度 0.2\" --execute --arm --takeoff\n"
            "  python path_planner_wifi.py --route route.json --execute\n\n"
            "Manual steps use the takeoff hover point as origin: 前/forward, 后/back, 左/left, 右/right, 上/up, 下/down, 高度/alt.\n"
            "CSV columns: x,y,alt,yaw_deg,hold. JSON can contain waypoints or a grid goal.\n"
        ),
    )
    parser.add_argument("--ui", action="store_true", help="Open the Tkinter path planning UI.")
    parser.add_argument("--simple", action="store_true", help="Simple interactive flow: p plan, l fly.")
    parser.add_argument("--execute", action="store_true", help="Actually send MAVLink setpoints.")
    parser.add_argument("--route", help="CSV or JSON route file.")
    parser.add_argument("--pattern", choices=["square", "line"], default="square")
    parser.add_argument("--manual-plan", action="store_true", help="Prompt for body-relative steps before takeoff.")
    parser.add_argument(
        "--manual-steps",
        help="Takeoff-origin steps, e.g. '前 1,上 0.3,高度 0.5' or 'forward 1; alt 0.5'. Implies --manual-plan.",
    )
    parser.add_argument("--size", type=float, default=1.0, help="Square side length in meters.")
    parser.add_argument("--goal", nargs=2, type=float, metavar=("X", "Y"), help="Line goal in meters.")
    parser.add_argument("--alt", type=float, default=1.0, help="Target relative altitude in meters.")
    parser.add_argument("--hold", type=float, default=0.5, help="Default hold time at each waypoint.")
    parser.add_argument("--relative", dest="relative", action="store_true", default=None)
    parser.add_argument("--absolute", dest="relative", action="store_false")
    parser.add_argument("--clearance", type=float, default=0.25, help="Obstacle inflation for grid planning.")
    parser.add_argument("--max-radius", type=float, default=5.0, help="Max allowed XY radius from start.")
    parser.add_argument("--max-alt", type=float, default=2.0, help="Max allowed target altitude.")
    parser.add_argument("--speed", type=float, default=0.35, help="XY command speed in m/s.")
    parser.add_argument("--climb-rate", type=float, default=0.25, help="Altitude command rate in m/s.")
    parser.add_argument("--period", type=float, default=0.2, help="Control loop period in seconds.")
    parser.add_argument("--acceptance", type=float, default=0.15, help="XY waypoint acceptance radius.")
    parser.add_argument("--alt-acceptance", type=float, default=0.15, help="Altitude acceptance in meters.")
    parser.add_argument("--timeout-per-meter", type=float, default=10.0)
    parser.add_argument("--min-leg-timeout", type=float, default=8.0)
    parser.add_argument("--ready-timeout", type=float, default=20.0)
    parser.add_argument("--pose-timeout", type=float, default=15.0)
    parser.add_argument("--mode-timeout", type=float, default=5.0, help="Seconds to wait for heartbeat mode confirmation.")
    parser.add_argument("--command-ack-timeout", type=float, default=3.0, help="Seconds to wait for COMMAND_ACK.")
    parser.add_argument(
        "--control-mode",
        choices=["guided", "auto", "none"],
        default="guided",
        help="MAV mode requested before position setpoints. Use auto to match the older ArUco demo.",
    )
    parser.add_argument("--arm", action="store_true", help="Send arm before path.")
    parser.add_argument("--takeoff", action="store_true", help="Send takeoff before path.")
    parser.add_argument("--takeoff-wait", type=float, default=20.0, help="Max seconds to wait for takeoff altitude.")
    parser.add_argument("--land", action="store_true", help="Send land after path.")
    parser.add_argument("--land-on-interrupt", action="store_true", help="Land if Ctrl+C interrupts execution.")
    parser.add_argument("--land-on-error", action="store_true", help="Land if execution fails after connecting.")
    return parser.parse_args(argv)


def validate_args(args) -> None:
    non_negative = [
        ("alt", args.alt),
        ("hold", args.hold),
        ("clearance", args.clearance),
        ("takeoff_wait", args.takeoff_wait),
    ]
    for name, value in non_negative:
        finite_float(value, name)
        if value < 0.0:
            raise ValueError("--{} must not be negative".format(name.replace("_", "-")))

    positive = [
        ("size", args.size),
        ("max_radius", args.max_radius),
        ("max_alt", args.max_alt),
        ("speed", args.speed),
        ("climb_rate", args.climb_rate),
        ("period", args.period),
        ("acceptance", args.acceptance),
        ("alt_acceptance", args.alt_acceptance),
        ("timeout_per_meter", args.timeout_per_meter),
        ("min_leg_timeout", args.min_leg_timeout),
        ("ready_timeout", args.ready_timeout),
        ("pose_timeout", args.pose_timeout),
        ("mode_timeout", args.mode_timeout),
        ("command_ack_timeout", args.command_ack_timeout),
    ]
    for name, value in positive:
        finite_float(value, name)
        if value <= 0.0:
            raise ValueError("--{} must be greater than 0".format(name.replace("_", "-")))

    if args.goal is not None:
        finite_float(args.goal[0], "goal x")
        finite_float(args.goal[1], "goal y")

    if (args.takeoff or args.simple) and args.takeoff_wait <= 0.0:
        raise ValueError("--takeoff-wait must be greater than 0 when takeoff is used")

    if args.simple and (args.route or manual_plan_requested(args)):
        raise ValueError("--simple uses p to plan; do not combine it with --route, --manual-plan, or --manual-steps")

    if manual_plan_requested(args) and args.route:
        raise ValueError("--route cannot be used with --manual-plan or --manual-steps")

    if manual_plan_requested(args) and args.relative is False:
        raise ValueError("--absolute cannot be used with --manual-plan or --manual-steps")

    if not args.simple and not manual_plan_requested(args) and not args.route and args.pattern == "line" and args.goal is None:
        raise ValueError("--pattern line requires --goal X Y")


def try_land(runner: WiFiPathRunner) -> None:
    try:
        if not runner.link.set_land():
            print("Land command was rejected")
    except Exception as exc:
        print("Land command failed:", exc)


def run_simple(args) -> int:
    runner = WiFiPathRunner()
    took_off = False
    try:
        runner.start()
        runner.wait_for_control_ready(args.ready_timeout)
        runner.wait_for_pose(args.pose_timeout)
        print("准备完成。输入 p 开始规划，输入 q 退出。")

        while True:
            command = read_simple_command("> ", ("p", "q"))
            if command == "q":
                return 0

            old_show_heartbeat = getattr(runner.link, "show_heartbeat", False)
            if hasattr(runner.link, "show_heartbeat"):
                runner.link.show_heartbeat = False
            try:
                relative_plan = make_manual_path(read_manual_steps(), args.hold)
            finally:
                if hasattr(runner.link, "show_heartbeat"):
                    runner.link.show_heartbeat = old_show_heartbeat

            home = runner.state()
            expected_origin = LocalState(home.x, home.y, args.alt, home.yaw)
            expected_path = materialize_path(relative_plan, expected_origin, True, True)
            validate_path(expected_path, expected_origin, args.max_radius, args.max_alt)
            print_path(relative_plan, "规划完成（起飞点原点，相对坐标）")
            print_path(expected_path, "预计飞行路径（按起飞高度 {:.2f} m）".format(args.alt))

            command = read_simple_command("输入 l 开始飞行，r 重新规划，q 退出 > ", ("l", "r", "q"))
            if command == "q":
                return 0
            if command == "r":
                continue

            if args.control_mode != "none":
                runner.link.set_control_mode(args.control_mode, armed=False)
            if not runner.link.set_arm(wait_ack=True, timeout_s=args.command_ack_timeout):
                raise RuntimeError("Arm command was rejected")
            runner.set_and_confirm_control_mode(args, armed=True)
            if not runner.link.set_takeoff(args.alt, wait_ack=True, timeout_s=args.command_ack_timeout):
                raise RuntimeError("Takeoff command was rejected")
            took_off = True
            runner.wait_for_altitude(args.alt, args.alt_acceptance, args.takeoff_wait)
            runner.set_and_confirm_control_mode(args, armed=True)

            takeoff_origin = runner.state()
            planned_path = materialize_path(relative_plan, takeoff_origin, True, True)
            validate_path(planned_path, takeoff_origin, args.max_radius, args.max_alt)
            print_path(planned_path, "开始飞行路径")
            runner.fly_path(planned_path, args)

            if args.land:
                if not runner.link.set_land(wait_ack=True, timeout_s=args.command_ack_timeout):
                    raise RuntimeError("Land command was rejected")
            return 0
    except KeyboardInterrupt:
        print("Interrupted")
        if took_off or args.land_on_interrupt:
            try_land(runner)
        return 130
    except Exception as exc:
        print("Error:", exc)
        if took_off or args.land_on_error:
            try_land(runner)
        return 1
    finally:
        runner.close()


def main(argv: Sequence[str]) -> int:
    args = parse_args(argv)
    if args.ui:
        from path_planner_wifi_ui import main as run_ui

        return run_ui()

    defer_manual_input = args.execute and args.manual_plan and not args.manual_steps
    try:
        validate_args(args)
        if defer_manual_input:
            relative_plan: List[Waypoint] = []
            relative = True
            body_relative = True
        else:
            relative_plan, relative, body_relative = build_relative_plan(args)
    except Exception as exc:
        print("Error:", exc)
        return 1

    if args.simple:
        return run_simple(args)

    if not args.execute:
        dry_home_alt = args.alt if body_relative else 0.0
        dry_home = LocalState(0.0, 0.0, dry_home_alt, 0.0)
        try:
            dry_path = materialize_path(relative_plan, dry_home, relative, body_relative)
            validate_path(dry_path, dry_home, args.max_radius, args.max_alt)
            if body_relative:
                print_path(relative_plan, "Planned path (takeoff-origin relative: x forward, y right, z up)")
                print_path(
                    dry_path,
                    "Expected executable path (assuming takeoff altitude {:.2f} m)".format(args.alt),
                )
            else:
                print_path(relative_plan, "Planned path (relative)" if relative else "Planned path (absolute)")
            print("Plan only. Add --execute when the aircraft is in a safe test area.")
            return 0
        except Exception as exc:
            print("Error:", exc)
            return 1

    runner = WiFiPathRunner()
    try:
        runner.start()
        runner.wait_for_control_ready(args.ready_timeout)
        runner.wait_for_pose(args.pose_timeout)

        home = runner.state()
        if defer_manual_input:
            relative_plan, relative, body_relative = build_relative_plan(args)

        planned_path = None

        if body_relative:
            print_path(relative_plan, "Manual path (takeoff-origin relative: x forward, y right, z up)")
            expected_origin_alt = args.alt if args.takeoff else home.alt
            expected_origin = LocalState(home.x, home.y, expected_origin_alt, home.yaw)
            expected_path = materialize_path(relative_plan, expected_origin, relative, body_relative)
            validate_path(expected_path, expected_origin, args.max_radius, args.max_alt)
        elif relative and args.takeoff:
            preview_path = materialize_path(relative_plan, home, relative, body_relative)
            validate_path(preview_path, home, args.max_radius, args.max_alt)
            print_path(preview_path, "Preview path (will refresh from takeoff origin)")
        else:
            planned_path = materialize_path(relative_plan, home, relative, body_relative)
            validate_path(planned_path, home, args.max_radius, args.max_alt)
            print_path(planned_path, "Executable path")

        if args.arm:
            if args.control_mode != "none":
                runner.link.set_control_mode(args.control_mode, armed=False)
            if not runner.link.set_arm(wait_ack=True, timeout_s=args.command_ack_timeout):
                raise RuntimeError("Arm command was rejected by pre-arm checks")
            runner.set_and_confirm_control_mode(args, armed=True)
        elif args.takeoff:
            runner.set_and_confirm_control_mode(args, armed=True)

        if args.takeoff:
            if not runner.link.set_takeoff(args.alt, wait_ack=True, timeout_s=args.command_ack_timeout):
                raise RuntimeError("Takeoff command was rejected by pre-arm checks")
            runner.wait_for_altitude(args.alt, args.alt_acceptance, args.takeoff_wait)
            runner.set_and_confirm_control_mode(args, armed=True)

        if planned_path is None:
            execution_origin = runner.state()
            planned_path = materialize_path(relative_plan, execution_origin, relative, body_relative)
            validate_path(planned_path, execution_origin, args.max_radius, args.max_alt)
            print_path(planned_path, "Executable path (takeoff-origin)" if args.takeoff else "Executable path")

        if not args.arm and not args.takeoff:
            runner.set_and_confirm_control_mode(args, armed=True)

        runner.fly_path(planned_path, args)

        if args.land:
            if not runner.link.set_land(wait_ack=True, timeout_s=args.command_ack_timeout):
                raise RuntimeError("Land command was rejected")
        return 0
    except KeyboardInterrupt:
        print("Interrupted")
        if args.land_on_interrupt:
            try_land(runner)
        return 130
    except Exception as exc:
        print("Error:", exc)
        if args.land_on_error:
            try_land(runner)
        return 1
    finally:
        runner.close()


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
