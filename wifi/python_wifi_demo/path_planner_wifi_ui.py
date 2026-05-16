#!/usr/bin/env python
# coding=utf-8

import json
import math
import os
import queue
import subprocess
import sys
import tempfile
import threading
try:
    import tkinter as tk
    from tkinter import filedialog, messagebox, ttk
except ImportError as exc:  # pragma: no cover - depends on local Python install.
    raise SystemExit("This UI requires tkinter: {}".format(exc))

CURRENT_DIR = os.path.dirname(os.path.abspath(__file__))
if CURRENT_DIR not in sys.path:
    sys.path.insert(0, CURRENT_DIR)

from path_planner_wifi import LocalState, Waypoint, plan_grid_route, validate_path


PLANNER_SCRIPT = os.path.join(CURRENT_DIR, "path_planner_wifi.py")


class PathPlannerApp:
    def __init__(self, root):
        self.root = root
        self.root.title("路径规划")
        self.root.geometry("1180x860")

        self.map_width_var = tk.StringVar(value="6.0")
        self.map_height_var = tk.StringVar(value="6.0")
        self.resolution_var = tk.StringVar(value="0.25")
        self.clearance_var = tk.StringVar(value="0.25")
        self.altitude_var = tk.StringVar(value="1.0")
        self.hold_var = tk.StringVar(value="0.5")
        self.takeoff_wait_var = tk.StringVar(value="20.0")
        self.max_radius_var = tk.StringVar(value="5.0")
        self.max_alt_var = tk.StringVar(value="2.0")
        self.start_x_var = tk.StringVar(value="0.0")
        self.start_y_var = tk.StringVar(value="0.0")
        self.goal_x_var = tk.StringVar(value="1.0")
        self.goal_y_var = tk.StringVar(value="1.0")
        self.tool_var = tk.StringVar(value="goal")
        self.route_mode_var = tk.StringVar(value="auto")
        self.arm_var = tk.BooleanVar(value=True)
        self.takeoff_var = tk.BooleanVar(value=True)
        self.land_var = tk.BooleanVar(value=True)
        self.control_mode_var = tk.StringVar(value="guided")
        self.status_var = tk.StringVar(value="左键按当前工具编辑地图，滚轮缩放，右键拖动画布。")
        self.cursor_var = tk.StringVar(value="")

        self.obstacle_cells = set()
        self.manual_waypoints = []
        self.current_waypoints = []
        self.scale = 90.0
        self.center_x = 0.0
        self.center_y = 0.0
        self.pan_last = None
        self.process_running = False
        self.output_queue = queue.Queue()
        self.temp_route_paths = []

        self._build_layout()
        self._bind_canvas()
        self.root.after(120, self.reset_view)
        self.root.after(100, self._flush_output_queue)
        self.root.protocol("WM_DELETE_WINDOW", self.close)

    def _build_layout(self):
        root_frame = ttk.Frame(self.root, padding=8)
        root_frame.pack(fill=tk.BOTH, expand=True)

        controls = ttk.Frame(root_frame, width=330)
        controls.pack(side=tk.LEFT, fill=tk.Y, padx=(0, 8))
        controls.pack_propagate(False)

        map_frame = ttk.Frame(root_frame)
        map_frame.pack(side=tk.RIGHT, fill=tk.BOTH, expand=True)

        self._build_plan_controls(controls)
        self._build_map_controls(controls)
        self._build_action_controls(controls)
        self._build_log(controls)

        self.canvas = tk.Canvas(
            map_frame,
            background="#f8fafc",
            highlightthickness=1,
            highlightbackground="#cbd5e1",
        )
        self.canvas.pack(fill=tk.BOTH, expand=True)

        bottom = ttk.Frame(map_frame)
        bottom.pack(fill=tk.X, pady=(6, 0))
        ttk.Label(bottom, textvariable=self.status_var).pack(side=tk.LEFT, fill=tk.X, expand=True)
        ttk.Label(bottom, textvariable=self.cursor_var).pack(side=tk.RIGHT)

    def _build_plan_controls(self, parent):
        frame = ttk.LabelFrame(parent, text="规划参数", padding=8)
        frame.pack(fill=tk.X, pady=(0, 8))

        rows = [
            ("地图宽 m", self.map_width_var),
            ("地图高 m", self.map_height_var),
            ("网格 m", self.resolution_var),
            ("避障余量 m", self.clearance_var),
            ("高度 m", self.altitude_var),
            ("悬停 s", self.hold_var),
            ("起飞等待 s", self.takeoff_wait_var),
        ]
        for index, (label, var) in enumerate(rows):
            row = index // 2
            col = (index % 2) * 2
            ttk.Label(frame, text=label).grid(row=row, column=col, sticky=tk.W, padx=(0, 4), pady=2)
            ttk.Entry(frame, textvariable=var, width=8).grid(row=row, column=col + 1, sticky=tk.EW, pady=2)

        for col in (1, 3):
            frame.columnconfigure(col, weight=1)

        points = ttk.LabelFrame(parent, text="起点 / 终点", padding=8)
        points.pack(fill=tk.X, pady=(0, 8))
        rows = [
            ("起点 X", self.start_x_var),
            ("起点 Y", self.start_y_var),
            ("终点 X", self.goal_x_var),
            ("终点 Y", self.goal_y_var),
            ("最大半径", self.max_radius_var),
            ("最大高度", self.max_alt_var),
        ]
        for index, (label, var) in enumerate(rows):
            row = index // 2
            col = (index % 2) * 2
            ttk.Label(points, text=label).grid(row=row, column=col, sticky=tk.W, padx=(0, 4), pady=2)
            ttk.Entry(points, textvariable=var, width=8).grid(row=row, column=col + 1, sticky=tk.EW, pady=2)
        for col in (1, 3):
            points.columnconfigure(col, weight=1)

    def _build_map_controls(self, parent):
        frame = ttk.LabelFrame(parent, text="地图工具", padding=8)
        frame.pack(fill=tk.X, pady=(0, 8))

        tools = [
            ("设起点", "start"),
            ("设终点", "goal"),
            ("手动航点", "manual_waypoint"),
            ("画障碍", "obstacle"),
            ("擦障碍", "erase"),
            ("拖动", "pan"),
        ]
        for index, (text, value) in enumerate(tools):
            ttk.Radiobutton(frame, text=text, value=value, variable=self.tool_var).grid(
                row=index // 2, column=index % 2, sticky=tk.W, pady=2
            )

        buttons = ttk.Frame(frame)
        buttons.grid(row=3, column=0, columnspan=2, sticky=tk.EW, pady=(8, 0))
        ttk.Button(buttons, text="+", width=4, command=lambda: self.zoom_at_center(1.25)).pack(side=tk.LEFT)
        ttk.Button(buttons, text="-", width=4, command=lambda: self.zoom_at_center(0.8)).pack(side=tk.LEFT, padx=4)
        ttk.Button(buttons, text="重置视图", command=self.reset_view).pack(side=tk.LEFT, padx=(0, 4))
        ttk.Button(buttons, text="清空障碍", command=self.clear_obstacles).pack(side=tk.LEFT)

        manual_buttons = ttk.Frame(frame)
        manual_buttons.grid(row=4, column=0, columnspan=2, sticky=tk.EW, pady=(6, 0))
        ttk.Button(manual_buttons, text="撤销航点", command=self.undo_manual_waypoint).pack(side=tk.LEFT)
        ttk.Button(manual_buttons, text="清空手动路径", command=self.clear_manual_waypoints).pack(side=tk.LEFT, padx=4)

        route_mode = ttk.Frame(frame)
        route_mode.grid(row=5, column=0, columnspan=2, sticky=tk.EW, pady=(6, 0))
        ttk.Label(route_mode, text="路线模式").pack(side=tk.LEFT)
        ttk.Radiobutton(
            route_mode,
            text="自动",
            value="auto",
            variable=self.route_mode_var,
            command=self.on_route_mode_changed,
        ).pack(side=tk.LEFT, padx=(8, 0))
        ttk.Radiobutton(
            route_mode,
            text="手动",
            value="manual",
            variable=self.route_mode_var,
            command=self.on_route_mode_changed,
        ).pack(side=tk.LEFT)

    def _build_action_controls(self, parent):
        frame = ttk.LabelFrame(parent, text="操作", padding=8)
        frame.pack(fill=tk.X, pady=(0, 8))

        ttk.Button(frame, text="规划路径", command=self.plan_current).pack(fill=tk.X, pady=2)
        ttk.Button(frame, text="保存路线 JSON", command=self.save_route).pack(fill=tk.X, pady=2)
        ttk.Button(frame, text="干运行验证", command=self.run_dry).pack(fill=tk.X, pady=2)

        execute_options = ttk.Frame(frame)
        execute_options.pack(fill=tk.X, pady=(6, 2))
        ttk.Checkbutton(execute_options, text="解锁", variable=self.arm_var).pack(side=tk.LEFT)
        ttk.Checkbutton(execute_options, text="起飞", variable=self.takeoff_var).pack(side=tk.LEFT, padx=8)
        ttk.Checkbutton(execute_options, text="降落", variable=self.land_var).pack(side=tk.LEFT)

        mode_options = ttk.Frame(frame)
        mode_options.pack(fill=tk.X, pady=(2, 2))
        ttk.Label(mode_options, text="Control mode").pack(side=tk.LEFT)
        ttk.Combobox(
            mode_options,
            textvariable=self.control_mode_var,
            values=("guided", "auto", "none"),
            width=8,
            state="readonly",
        ).pack(side=tk.LEFT, padx=(8, 0))

        self.execute_button = ttk.Button(frame, text="执行飞行", command=self.run_execute)
        self.execute_button.pack(fill=tk.X, pady=(4, 0))

    def _build_log(self, parent):
        frame = ttk.LabelFrame(parent, text="输出", padding=8)
        frame.pack(fill=tk.BOTH, expand=True)
        self.log = tk.Text(frame, height=22, wrap=tk.WORD)
        self.log.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scroll = ttk.Scrollbar(frame, command=self.log.yview)
        scroll.pack(side=tk.RIGHT, fill=tk.Y)
        self.log.configure(yscrollcommand=scroll.set)

    def _bind_canvas(self):
        self.canvas.bind("<Configure>", lambda event: self.redraw())
        self.canvas.bind("<Button-1>", self.on_left_down)
        self.canvas.bind("<B1-Motion>", self.on_left_drag)
        self.canvas.bind("<ButtonPress-2>", self.on_pan_start)
        self.canvas.bind("<B2-Motion>", self.on_pan_drag)
        self.canvas.bind("<ButtonPress-3>", self.on_pan_start)
        self.canvas.bind("<B3-Motion>", self.on_pan_drag)
        self.canvas.bind("<MouseWheel>", self.on_mousewheel)
        self.canvas.bind("<Button-4>", lambda event: self.zoom_at(event.x, event.y, 1.12))
        self.canvas.bind("<Button-5>", lambda event: self.zoom_at(event.x, event.y, 0.89))
        self.canvas.bind("<Motion>", self.on_motion)

    def read_float(self, var, name, positive=False, non_negative=False):
        try:
            value = float(var.get())
        except ValueError:
            raise ValueError("{} 必须是数字".format(name))
        if not math.isfinite(value):
            raise ValueError("{} 必须是有限数字".format(name))
        if positive and value <= 0.0:
            raise ValueError("{} 必须大于 0".format(name))
        if non_negative and value < 0.0:
            raise ValueError("{} 不能为负数".format(name))
        return value

    def get_settings(self):
        settings = {
            "width": self.read_float(self.map_width_var, "地图宽", positive=True),
            "height": self.read_float(self.map_height_var, "地图高", positive=True),
            "resolution": self.read_float(self.resolution_var, "网格", positive=True),
            "clearance": self.read_float(self.clearance_var, "避障余量", non_negative=True),
            "altitude": self.read_float(self.altitude_var, "高度", non_negative=True),
            "hold": self.read_float(self.hold_var, "悬停时间", non_negative=True),
            "takeoff_wait": self.read_float(self.takeoff_wait_var, "起飞等待", positive=True),
            "max_radius": self.read_float(self.max_radius_var, "最大半径", positive=True),
            "max_alt": self.read_float(self.max_alt_var, "最大高度", positive=True),
            "start": (
                self.read_float(self.start_x_var, "起点 X"),
                self.read_float(self.start_y_var, "起点 Y"),
            ),
            "goal": (
                self.read_float(self.goal_x_var, "终点 X"),
                self.read_float(self.goal_y_var, "终点 Y"),
            ),
        }
        if settings["width"] / settings["resolution"] > 600 or settings["height"] / settings["resolution"] > 600:
            raise ValueError("地图网格太密，请增大网格尺寸或缩小地图。")
        return settings

    def get_bounds(self, settings=None):
        if settings is None:
            settings = self.get_settings()
        half_width = settings["width"] / 2.0
        half_height = settings["height"] / 2.0
        return -half_width, -half_height, half_width, half_height

    def world_to_screen(self, x, y):
        width = max(self.canvas.winfo_width(), 1)
        height = max(self.canvas.winfo_height(), 1)
        sx = width / 2.0 + (x - self.center_x) * self.scale
        sy = height / 2.0 - (y - self.center_y) * self.scale
        return sx, sy

    def screen_to_world(self, sx, sy):
        width = max(self.canvas.winfo_width(), 1)
        height = max(self.canvas.winfo_height(), 1)
        x = self.center_x + (sx - width / 2.0) / self.scale
        y = self.center_y - (sy - height / 2.0) / self.scale
        return x, y

    def world_to_cell(self, x, y, settings=None):
        if settings is None:
            settings = self.get_settings()
        min_x, min_y, max_x, max_y = self.get_bounds(settings)
        resolution = settings["resolution"]
        ix = int(round((x - min_x) / resolution))
        iy = int(round((y - min_y) / resolution))
        max_ix = int(math.floor((max_x - min_x) / resolution))
        max_iy = int(math.floor((max_y - min_y) / resolution))
        ix = max(0, min(max_ix, ix))
        iy = max(0, min(max_iy, iy))
        return ix, iy

    def cell_to_world(self, cell, settings=None):
        if settings is None:
            settings = self.get_settings()
        min_x, min_y, _max_x, _max_y = self.get_bounds(settings)
        resolution = settings["resolution"]
        return min_x + cell[0] * resolution, min_y + cell[1] * resolution

    def point_in_bounds(self, point, settings):
        min_x, min_y, max_x, max_y = self.get_bounds(settings)
        return min_x <= point[0] <= max_x and min_y <= point[1] <= max_y

    def cleanup_obstacles(self, settings=None):
        if settings is None:
            settings = self.get_settings()
        min_x, min_y, max_x, max_y = self.get_bounds(settings)
        max_ix = int(math.floor((max_x - min_x) / settings["resolution"]))
        max_iy = int(math.floor((max_y - min_y) / settings["resolution"]))
        self.obstacle_cells = {
            cell for cell in self.obstacle_cells if 0 <= cell[0] <= max_ix and 0 <= cell[1] <= max_iy
        }

    def cell_obstacle(self, cell, settings):
        x, y = self.cell_to_world(cell, settings)
        half = settings["resolution"] / 2.0
        return {
            "type": "rect",
            "min_x": x - half,
            "min_y": y - half,
            "max_x": x + half,
            "max_y": y + half,
        }

    def build_route_data(self):
        settings = self.get_settings()
        if not self.point_in_bounds(settings["start"], settings):
            raise ValueError("起点在地图范围外")
        if not self.point_in_bounds(settings["goal"], settings):
            raise ValueError("终点在地图范围外")
        self.cleanup_obstacles(settings)
        min_x, min_y, max_x, max_y = self.get_bounds(settings)
        return {
            "relative": True,
            "start": [settings["start"][0], settings["start"][1]],
            "goal": [settings["goal"][0], settings["goal"][1]],
            "bounds": [min_x, min_y, max_x, max_y],
            "resolution": settings["resolution"],
            "clearance": settings["clearance"],
            "alt": settings["altitude"],
            "hold": settings["hold"],
            "obstacles": [self.cell_obstacle(cell, settings) for cell in sorted(self.obstacle_cells)],
        }, settings

    def build_waypoint_route_data(self, waypoints, settings):
        start_x, start_y = settings["start"]
        route_waypoints = []
        for waypoint in waypoints:
            item = {
                "x": waypoint.x - start_x,
                "y": waypoint.y - start_y,
                "alt": waypoint.alt,
                "hold": waypoint.hold,
            }
            if waypoint.yaw is not None:
                item["yaw"] = waypoint.yaw
            route_waypoints.append(item)
        return {"relative": True, "waypoints": route_waypoints}

    def reset_view(self):
        try:
            settings = self.get_settings()
        except ValueError as exc:
            self.status_var.set(str(exc))
            return
        canvas_width = max(self.canvas.winfo_width(), 1)
        canvas_height = max(self.canvas.winfo_height(), 1)
        self.scale = max(10.0, min((canvas_width - 60) / settings["width"], (canvas_height - 60) / settings["height"]))
        self.center_x = 0.0
        self.center_y = 0.0
        self.redraw()

    def zoom_at_center(self, factor):
        width = max(self.canvas.winfo_width(), 1)
        height = max(self.canvas.winfo_height(), 1)
        self.zoom_at(width / 2.0, height / 2.0, factor)

    def zoom_at(self, sx, sy, factor):
        before = self.screen_to_world(sx, sy)
        self.scale = max(10.0, min(800.0, self.scale * factor))
        after = self.screen_to_world(sx, sy)
        self.center_x += before[0] - after[0]
        self.center_y += before[1] - after[1]
        self.redraw()

    def on_mousewheel(self, event):
        factor = 1.12 if event.delta > 0 else 0.89
        self.zoom_at(event.x, event.y, factor)

    def on_motion(self, event):
        x, y = self.screen_to_world(event.x, event.y)
        self.cursor_var.set("x={:.2f}  y={:.2f}  zoom={:.0f}px/m".format(x, y, self.scale))

    def on_pan_start(self, event):
        self.pan_last = (event.x, event.y)

    def on_pan_drag(self, event):
        if self.pan_last is None:
            self.pan_last = (event.x, event.y)
            return
        dx = event.x - self.pan_last[0]
        dy = event.y - self.pan_last[1]
        self.center_x -= dx / self.scale
        self.center_y += dy / self.scale
        self.pan_last = (event.x, event.y)
        self.redraw()

    def on_left_down(self, event):
        if self.tool_var.get() == "pan":
            self.on_pan_start(event)
            return
        self.apply_tool(event.x, event.y)

    def on_left_drag(self, event):
        if self.tool_var.get() == "pan":
            self.on_pan_drag(event)
            return
        if self.tool_var.get() in ("obstacle", "erase"):
            self.apply_tool(event.x, event.y)

    def reset_current_path_after_map_edit(self):
        if self.route_mode_var.get() == "manual":
            self.current_waypoints = list(self.manual_waypoints)
        else:
            self.current_waypoints = []

    def apply_tool(self, sx, sy):
        try:
            settings = self.get_settings()
        except ValueError as exc:
            self.status_var.set(str(exc))
            return
        x, y = self.screen_to_world(sx, sy)
        if not self.point_in_bounds((x, y), settings):
            return

        cell = self.world_to_cell(x, y, settings)
        snapped_x, snapped_y = self.cell_to_world(cell, settings)
        tool = self.tool_var.get()
        if tool == "start":
            self.start_x_var.set("{:.2f}".format(snapped_x))
            self.start_y_var.set("{:.2f}".format(snapped_y))
            self.reset_current_path_after_map_edit()
            self.status_var.set("已设置起点")
        elif tool == "goal":
            self.goal_x_var.set("{:.2f}".format(snapped_x))
            self.goal_y_var.set("{:.2f}".format(snapped_y))
            self.reset_current_path_after_map_edit()
            self.status_var.set("已设置终点")
        elif tool == "manual_waypoint":
            waypoint = Waypoint(snapped_x, snapped_y, settings["altitude"], hold=settings["hold"])
            self.manual_waypoints.append(waypoint)
            self.current_waypoints = list(self.manual_waypoints)
            self.route_mode_var.set("manual")
            self.goal_x_var.set("{:.2f}".format(snapped_x))
            self.goal_y_var.set("{:.2f}".format(snapped_y))
            self.status_var.set("已添加手动航点：{}".format(len(self.manual_waypoints)))
        elif tool == "obstacle":
            self.obstacle_cells.add(cell)
            self.reset_current_path_after_map_edit()
            self.status_var.set("已添加障碍：{}".format(len(self.obstacle_cells)))
        elif tool == "erase":
            self.obstacle_cells.discard(cell)
            self.reset_current_path_after_map_edit()
            self.status_var.set("已删除障碍：{}".format(len(self.obstacle_cells)))
        self.redraw()

    def clear_obstacles(self):
        self.obstacle_cells.clear()
        self.reset_current_path_after_map_edit()
        self.status_var.set("障碍已清空")
        self.redraw()

    def undo_manual_waypoint(self):
        if not self.manual_waypoints:
            self.status_var.set("没有可撤销的手动航点")
            return
        self.manual_waypoints.pop()
        self.current_waypoints = list(self.manual_waypoints)
        self.route_mode_var.set("manual")
        self.status_var.set("已撤销手动航点：{}".format(len(self.manual_waypoints)))
        self.redraw()

    def clear_manual_waypoints(self):
        self.manual_waypoints = []
        if self.route_mode_var.get() == "manual":
            self.current_waypoints = []
        self.status_var.set("手动路径已清空")
        self.redraw()

    def on_route_mode_changed(self):
        if self.route_mode_var.get() == "manual":
            self.current_waypoints = list(self.manual_waypoints)
            self.status_var.set("手动模式：点击“手动航点”后在地图上添加航点")
        else:
            self.current_waypoints = []
            self.status_var.set("自动模式：设置起点、终点和障碍后点击规划路径")
        self.redraw()

    def draw_line_world(self, x0, y0, x1, y1, **kwargs):
        sx0, sy0 = self.world_to_screen(x0, y0)
        sx1, sy1 = self.world_to_screen(x1, y1)
        self.canvas.create_line(sx0, sy0, sx1, sy1, **kwargs)

    def draw_oval_world(self, x, y, radius_px, **kwargs):
        sx, sy = self.world_to_screen(x, y)
        self.canvas.create_oval(sx - radius_px, sy - radius_px, sx + radius_px, sy + radius_px, **kwargs)

    def draw_rect_world(self, x0, y0, x1, y1, **kwargs):
        sx0, sy0 = self.world_to_screen(x0, y0)
        sx1, sy1 = self.world_to_screen(x1, y1)
        left, right = sorted((sx0, sx1))
        top, bottom = sorted((sy0, sy1))
        self.canvas.create_rectangle(left, top, right, bottom, **kwargs)

    def redraw(self):
        if not hasattr(self, "canvas"):
            return
        self.canvas.delete("all")
        try:
            settings = self.get_settings()
            self.cleanup_obstacles(settings)
        except ValueError:
            return

        min_x, min_y, max_x, max_y = self.get_bounds(settings)
        resolution = settings["resolution"]
        self._draw_grid(min_x, min_y, max_x, max_y, resolution)
        self._draw_obstacles(settings)
        self._draw_path(settings)
        self._draw_points(settings)

    def _draw_grid(self, min_x, min_y, max_x, max_y, resolution):
        step = resolution
        while self.scale * step < 14.0:
            step *= 2.0

        start_x = math.ceil(min_x / step) * step
        x = start_x
        while x <= max_x + 1e-9:
            color = "#e2e8f0"
            self.draw_line_world(x, min_y, x, max_y, fill=color)
            x += step

        start_y = math.ceil(min_y / step) * step
        y = start_y
        while y <= max_y + 1e-9:
            color = "#e2e8f0"
            self.draw_line_world(min_x, y, max_x, y, fill=color)
            y += step

        if min_x <= 0.0 <= max_x:
            self.draw_line_world(0.0, min_y, 0.0, max_y, fill="#94a3b8", width=2)
        if min_y <= 0.0 <= max_y:
            self.draw_line_world(min_x, 0.0, max_x, 0.0, fill="#94a3b8", width=2)

        self.draw_rect_world(min_x, min_y, max_x, max_y, outline="#334155", width=2)

    def _draw_obstacles(self, settings):
        half = settings["resolution"] / 2.0
        for cell in self.obstacle_cells:
            x, y = self.cell_to_world(cell, settings)
            self.draw_rect_world(x - half, y - half, x + half, y + half, fill="#475569", outline="#1e293b")

    def _draw_path(self, settings):
        if not self.current_waypoints:
            return
        points = [settings["start"]] + [(waypoint.x, waypoint.y) for waypoint in self.current_waypoints]
        screen_points = []
        for x, y in points:
            screen_points.extend(self.world_to_screen(x, y))
        color = "#ea580c" if self.route_mode_var.get() == "manual" else "#2563eb"
        text_color = "#c2410c" if self.route_mode_var.get() == "manual" else "#1d4ed8"
        if len(screen_points) >= 4:
            self.canvas.create_line(*screen_points, fill=color, width=3, smooth=False)
        for index, (x, y) in enumerate(points[1:], start=1):
            self.draw_oval_world(x, y, 4, fill=color, outline="")
            sx, sy = self.world_to_screen(x, y)
            self.canvas.create_text(sx + 8, sy - 8, text=str(index), fill=text_color, anchor=tk.W)

    def _draw_points(self, settings):
        start_x, start_y = settings["start"]
        goal_x, goal_y = settings["goal"]
        self.draw_oval_world(start_x, start_y, 7, fill="#22c55e", outline="#166534", width=2)
        self.draw_oval_world(goal_x, goal_y, 7, fill="#ef4444", outline="#991b1b", width=2)
        sx, sy = self.world_to_screen(start_x, start_y)
        gx, gy = self.world_to_screen(goal_x, goal_y)
        self.canvas.create_text(sx + 10, sy - 12, text="起点", fill="#166534", anchor=tk.W)
        self.canvas.create_text(gx + 10, gy - 12, text="终点", fill="#991b1b", anchor=tk.W)

    def plan_current(self):
        try:
            route_data, settings = self.build_route_data()
            waypoints = plan_grid_route(
                route_data,
                settings["altitude"],
                settings["hold"],
                settings["clearance"],
            )
            validate_path(
                waypoints,
                LocalState(settings["start"][0], settings["start"][1], 0.0, 0.0),
                settings["max_radius"],
                settings["max_alt"],
            )
        except Exception as exc:
            messagebox.showerror("规划失败", str(exc))
            self.status_var.set("规划失败：{}".format(exc))
            return None

        self.route_mode_var.set("auto")
        self.current_waypoints = waypoints
        self.redraw()
        self.append_log("规划成功：{} 个航点".format(len(waypoints)))
        for index, waypoint in enumerate(waypoints, start=1):
            self.append_log(
                "  {:02d}: x={:.2f}, y={:.2f}, alt={:.2f}, hold={:.1f}s".format(
                    index, waypoint.x, waypoint.y, waypoint.alt, waypoint.hold
                )
            )
        self.status_var.set("规划成功：{} 个航点".format(len(waypoints)))
        return self.build_waypoint_route_data(waypoints, settings)

    def build_manual_route_data(self):
        settings = self.get_settings()
        if not self.point_in_bounds(settings["start"], settings):
            raise ValueError("起点在地图范围外")
        if not self.manual_waypoints:
            raise ValueError("请先选择“手动航点”，然后在地图上点击添加航点")

        waypoints = [
            Waypoint(waypoint.x, waypoint.y, settings["altitude"], hold=settings["hold"])
            for waypoint in self.manual_waypoints
        ]
        for index, waypoint in enumerate(waypoints, start=1):
            if not self.point_in_bounds((waypoint.x, waypoint.y), settings):
                raise ValueError("手动航点 {} 在地图范围外".format(index))

        validate_path(
            waypoints,
            LocalState(settings["start"][0], settings["start"][1], 0.0, 0.0),
            settings["max_radius"],
            settings["max_alt"],
        )

        route_data = self.build_waypoint_route_data(waypoints, settings)
        self.route_mode_var.set("manual")
        self.current_waypoints = waypoints
        self.redraw()
        self.append_log("手动路径就绪：{} 个航点".format(len(waypoints)))
        for index, waypoint in enumerate(waypoints, start=1):
            self.append_log(
                "  {:02d}: x={:.2f}, y={:.2f}, alt={:.2f}, hold={:.1f}s".format(
                    index, waypoint.x, waypoint.y, waypoint.alt, waypoint.hold
                )
            )
        self.status_var.set("手动路径就绪：{} 个航点".format(len(waypoints)))
        return route_data

    def prepare_current_route(self):
        if self.route_mode_var.get() == "manual":
            try:
                return self.build_manual_route_data()
            except Exception as exc:
                messagebox.showerror("手动路径失败", str(exc))
                self.status_var.set("手动路径失败：{}".format(exc))
                return None
        return self.plan_current()

    def save_route(self):
        route_data = self.prepare_current_route()
        if route_data is None:
            return
        path = filedialog.asksaveasfilename(
            title="保存路线",
            defaultextension=".json",
            filetypes=[("JSON route", "*.json"), ("All files", "*.*")],
        )
        if not path:
            return
        try:
            with open(path, "w", encoding="utf-8") as handle:
                json.dump(route_data, handle, ensure_ascii=False, indent=2)
                handle.write("\n")
        except OSError as exc:
            messagebox.showerror("保存失败", str(exc))
            return
        self.append_log("已保存路线：{}".format(path))
        self.status_var.set("已保存路线 JSON")

    def write_temp_route(self):
        route_data = self.prepare_current_route()
        if route_data is None:
            return None
        fd, path = tempfile.mkstemp(prefix="path_planner_ui_", suffix=".json")
        with os.fdopen(fd, "w", encoding="utf-8") as handle:
            json.dump(route_data, handle, ensure_ascii=False, indent=2)
            handle.write("\n")
        self.temp_route_paths.append(path)
        return path

    def common_process_args(self, route_path, execute):
        settings = self.get_settings()
        args = [
            sys.executable,
            PLANNER_SCRIPT,
            "--route",
            route_path,
            "--max-radius",
            str(settings["max_radius"]),
            "--max-alt",
            str(settings["max_alt"]),
            "--control-mode",
            self.control_mode_var.get(),
        ]
        if execute:
            args.append("--execute")
            if self.arm_var.get():
                args.append("--arm")
            if self.takeoff_var.get():
                args.append("--takeoff")
                args.extend(["--takeoff-wait", str(settings["takeoff_wait"])])
            if self.land_var.get():
                args.append("--land")
                args.append("--land-on-error")
                args.append("--land-on-interrupt")
        return args

    def run_dry(self):
        route_path = self.write_temp_route()
        if route_path is None:
            return
        self.start_process(self.common_process_args(route_path, execute=False), "干运行验证")

    def run_execute(self):
        route_path = self.write_temp_route()
        if route_path is None:
            return
        confirmed = messagebox.askyesno(
            "确认执行",
            "即将通过 WiFi 发送飞行指令。请确认飞机在安全测试区域，电池和急停准备就绪。",
        )
        if not confirmed:
            return
        self.start_process(self.common_process_args(route_path, execute=True), "执行飞行")

    def start_process(self, args, title):
        if self.process_running:
            messagebox.showinfo("正在运行", "已有命令正在运行，请等待结束。")
            return
        self.process_running = True
        self.execute_button.configure(state=tk.DISABLED)
        self.append_log("")
        self.append_log("{}：{}".format(title, " ".join(args)))
        thread = threading.Thread(target=self._run_process_thread, args=(args,), daemon=True)
        thread.start()

    def _run_process_thread(self, args):
        try:
            process = subprocess.Popen(
                args,
                cwd=CURRENT_DIR,
                stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT,
                universal_newlines=True,
            )
            assert process.stdout is not None
            for line in process.stdout:
                self.output_queue.put(("line", line.rstrip("\n")))
            return_code = process.wait()
            self.output_queue.put(("done", return_code))
        except Exception as exc:
            self.output_queue.put(("error", str(exc)))

    def _flush_output_queue(self):
        try:
            while True:
                kind, payload = self.output_queue.get_nowait()
                if kind == "line":
                    self.append_log(payload)
                elif kind == "done":
                    self.append_log("命令结束，退出码：{}".format(payload))
                    self.status_var.set("命令结束，退出码：{}".format(payload))
                    self.process_running = False
                    self.execute_button.configure(state=tk.NORMAL)
                elif kind == "error":
                    self.append_log("命令启动失败：{}".format(payload))
                    self.status_var.set("命令启动失败")
                    self.process_running = False
                    self.execute_button.configure(state=tk.NORMAL)
        except queue.Empty:
            pass
        self.root.after(100, self._flush_output_queue)

    def append_log(self, text):
        self.log.insert(tk.END, text + "\n")
        self.log.see(tk.END)

    def close(self):
        for path in self.temp_route_paths:
            try:
                os.remove(path)
            except OSError:
                pass
        self.root.destroy()


def main():
    root = tk.Tk()
    app = PathPlannerApp(root)
    root.mainloop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
