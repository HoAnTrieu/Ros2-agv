"""Logic độc lập GUI: sơ đồ kho, thuật toán A*, mô phỏng AGV Mecanum và AS/RS."""
from __future__ import annotations
from dataclasses import asdict, dataclass, field
from datetime import datetime
import heapq
import json
import math
from pathlib import Path
from typing import Callable


def clamp(v: float, low: float, high: float) -> float:
    return max(low, min(high, v))


def wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2 * math.pi) - math.pi


@dataclass
class RobotConfig:
    radius: float = 0.0394
    nominal_radius: float = 0.040
    half_wheelbase: float = 0.080
    half_track: float = 0.095
    gear_ratio: float = 30.0
    encoder_ppr: int = 11
    encoder_decode: int = 4
    ticks_per_meter: float = 5173.75
    slip_factor_reference: float = 0.98508
    wheel_max_base: float = 17.77
    wheel_max_nav: float = 9.55
    vx_max: float = 0.18
    vy_max: float = 0.10
    wz_max: float = 0.55
    base_wz_max: float = 2.0
    acceleration_x: float = 0.35
    acceleration_y: float = 0.35
    acceleration_w: float = 0.80
    body_length: float = 0.28
    body_width: float = 0.23
    body_height: float = 0.07
    robot_mass: float = 2.5
    dt: float = 0.05
    uart_dt: float = 0.05
    base_dt: float = 0.04
    ekf_dt: float = 1.0 / 30.0
    nav2_dt: float = 0.10
    nav2_prediction_horizon: float = 1.5
    simulated_slip_percent: float = 1.5
    clearance_margin: float = 0.015

    @property
    def counts_per_wheel_revolution(self) -> int:
        return int(self.encoder_ppr * self.encoder_decode * self.gear_ratio)

    def validate(self) -> None:
        for name in ("radius", "half_wheelbase", "half_track", "gear_ratio", "ticks_per_meter",
                     "wheel_max_nav", "vx_max", "vy_max", "wz_max", "acceleration_x",
                     "acceleration_y", "acceleration_w", "body_length", "body_width", "dt"):
            if getattr(self, name) <= 0:
                raise ValueError(f"{name} phải > 0")
        if not (0 <= self.simulated_slip_percent < 70):
            raise ValueError("Độ trượt mô phỏng phải nằm trong [0, 70)%")


def mecanum_inverse(vx: float, vy: float, wz: float, cfg: RobotConfig) -> tuple[float, float, float, float]:
    k = cfg.half_wheelbase + cfg.half_track
    r = cfg.radius
    return ((vx - vy - k * wz) / r,
            (vx + vy + k * wz) / r,
            (vx + vy - k * wz) / r,
            (vx - vy + k * wz) / r)


def mecanum_forward(wheels: tuple[float, float, float, float], cfg: RobotConfig) -> tuple[float, float, float]:
    fl, fr, rl, rr = wheels
    r = cfg.radius
    k = cfg.half_wheelbase + cfg.half_track
    return (r * (fl + fr + rl + rr) / 4,
            r * (-fl + fr + rl - rr) / 4,
            r * (-fl + fr - rl + rr) / (4 * k))


@dataclass
class Pose:
    x: float = 0.0
    y: float = 0.0
    yaw: float = 0.0


@dataclass
class Cell:
    kind: str = "floor"  # floor, rack, obstacle, inbound, outbound, home
    sku: str = ""
    product: str = ""
    reserved_by: str = ""


@dataclass
class Warehouse:
    cols: int = 26
    rows: int = 18
    resolution: float = 0.25
    cells: list[list[Cell]] = field(default_factory=list)

    def __post_init__(self) -> None:
        if not self.cells:
            self.cells = [[Cell() for _ in range(self.cols)] for _ in range(self.rows)]

    @classmethod
    def demo(cls) -> "Warehouse":
        w = cls()
        for x0 in (6, 12, 18):
            for x in (x0, x0 + 1):
                for y in list(range(3, 6)) + list(range(10, 13)):
                    w.cells[y][x].kind = "rack"
        for col, kind in ((2, "inbound"), (23, "outbound"), (12, "home")):
            w.cells[16][col].kind = kind
        for i, (r, c) in enumerate(w.racks()[:9], 1):
            w.cells[r][c].sku = f"SKU-{(i % 4) + 1:03}"
            w.cells[r][c].product = f"Hàng mẫu {(i % 4) + 1}"
        return w

    def inside(self, row: int, col: int) -> bool:
        return 0 <= row < self.rows and 0 <= col < self.cols

    def cell(self, rc: tuple[int, int]) -> Cell:
        return self.cells[rc[0]][rc[1]]

    def racks(self) -> list[tuple[int, int]]:
        return [(r, c) for r in range(self.rows) for c in range(self.cols) if self.cells[r][c].kind == "rack"]

    def find(self, kind: str) -> tuple[int, int] | None:
        return next(((r, c) for r in range(self.rows) for c in range(self.cols)
                     if self.cells[r][c].kind == kind), None)

    def center(self, rc: tuple[int, int]) -> tuple[float, float]:
        r, c = rc
        return ((c + .5) * self.resolution, (self.rows - r - .5) * self.resolution)

    def grid_at(self, x: float, y: float) -> tuple[int, int] | None:
        col = int(x / self.resolution)
        row = self.rows - 1 - int(y / self.resolution)
        if self.inside(row, col):
            return row, col
        return None

    def walkable_at(self, x: float, y: float, cfg: RobotConfig) -> bool:
        # Bao robot bởi hình tròn để A* và kiểm tra va chạm bảo thủ theo mọi hướng.
        rad = math.hypot(cfg.body_length / 2, cfg.body_width / 2) + cfg.clearance_margin
        if x - rad < 0 or y - rad < 0 or x + rad > self.cols * self.resolution or y + rad > self.rows * self.resolution:
            return False
        c0 = max(0, int((x - rad) / self.resolution) - 1)
        c1 = min(self.cols - 1, int((x + rad) / self.resolution) + 1)
        r0 = max(0, self.rows - 1 - int((y + rad) / self.resolution) - 1)
        r1 = min(self.rows - 1, self.rows - 1 - int((y - rad) / self.resolution) + 1)
        for row in range(r0, r1 + 1):
            for col in range(c0, c1 + 1):
                if self.cells[row][col].kind not in ("rack", "obstacle"):
                    continue
                x0 = col * self.resolution
                x1 = x0 + self.resolution
                y0 = (self.rows - row - 1) * self.resolution
                y1 = y0 + self.resolution
                near_x = clamp(x, x0, x1)
                near_y = clamp(y, y0, y1)
                if (x - near_x) ** 2 + (y - near_y) ** 2 < rad ** 2:
                    return False
        return True

    def walkable(self, rc: tuple[int, int], cfg: RobotConfig) -> bool:
        if not self.inside(*rc):
            return False
        if self.cell(rc).kind in ("rack", "obstacle"):
            return False
        return self.walkable_at(*self.center(rc), cfg)

    def approach_cells(self, rack: tuple[int, int], cfg: RobotConfig) -> list[tuple[int, int]]:
        r, c = rack
        candidates = []
        for dy in range(-3, 4):
            for dx in range(-3, 4):
                if 2 <= abs(dy) + abs(dx) <= 3 and (dy == 0 or dx == 0):
                    rc = r + dy, c + dx
                    if self.walkable(rc, cfg):
                        candidates.append(rc)
        return candidates

    def put(self, rc: tuple[int, int], kind: str) -> None:
        if kind not in ("floor", "rack", "obstacle", "inbound", "outbound", "home"):
            raise ValueError("Loại ô không hợp lệ")
        if not self.inside(*rc):
            raise ValueError("Ô nằm ngoài bản đồ")
        if kind in ("inbound", "outbound", "home"):
            existing = self.find(kind)
            if existing and existing != rc:
                self.cell(existing).kind = "floor"
        current = self.cell(rc)
        if current.reserved_by:
            raise ValueError("Không thể sửa ô đang được đặt trước bởi nhiệm vụ")
        if current.sku and kind != "rack":
            raise ValueError("Ô có hàng. Hãy xuất/giải phóng hàng trước khi xóa kệ")
        current.kind = kind
        if kind != "rack":
            current.sku = ""
            current.product = ""

    def stats(self) -> dict:
        racks = self.racks()
        used = sum(bool(self.cell(rc).sku) for rc in racks)
        return {"racks": len(racks), "used": used, "free": len(racks) - used,
                "reserved": sum(bool(self.cell(rc).reserved_by) for rc in racks)}

    def to_dict(self) -> dict:
        return {"cols": self.cols, "rows": self.rows, "resolution": self.resolution,
                "cells": [[asdict(c) for c in row] for row in self.cells]}

    @classmethod
    def from_dict(cls, value: dict) -> "Warehouse":
        cols, rows = int(value["cols"]), int(value["rows"])
        if not (8 <= cols <= 80 and 8 <= rows <= 60):
            raise ValueError("Kích thước lưới không hợp lệ")
        raw = value["cells"]
        if len(raw) != rows or any(len(line) != cols for line in raw):
            raise ValueError("Ma trận ô không khớp kích thước")
        cells = [[Cell(**item) for item in line] for line in raw]
        out = cls(cols, rows, float(value["resolution"]), cells)
        if not (0.1 <= out.resolution <= 2):
            raise ValueError("Độ phân giải không hợp lệ")
        return out


def astar(warehouse: Warehouse, cfg: RobotConfig, start: tuple[int, int], goal: tuple[int, int]) -> list[tuple[int, int]]:
    if not warehouse.walkable(start, cfg) or not warehouse.walkable(goal, cfg):
        return []
    def h(p: tuple[int, int]) -> float:
        return math.hypot(p[0] - goal[0], p[1] - goal[1])
    frontier: list[tuple[float, int, tuple[int, int]]] = [(h(start), 0, start)]
    counter = 0
    best = {start: 0.0}
    parent = {}
    directions = [(dr, dc) for dr in (-1, 0, 1) for dc in (-1, 0, 1) if dr or dc]
    while frontier:
        _, _, node = heapq.heappop(frontier)
        if node == goal:
            path = [node]
            while node != start:
                node = parent[node]
                path.append(node)
            return list(reversed(path))
        for dr, dc in directions:
            nxt = node[0] + dr, node[1] + dc
            if not warehouse.walkable(nxt, cfg):
                continue
            # Chặn chéo xuyên góc và đảm bảo toàn đoạn nối không đâm vật cản.
            if dr and dc and (not warehouse.walkable((node[0] + dr, node[1]), cfg)
                              or not warehouse.walkable((node[0], node[1] + dc), cfg)):
                continue
            ax, ay = warehouse.center(node)
            bx, by = warehouse.center(nxt)
            if any(not warehouse.walkable_at(ax + (bx - ax) * t / 4, ay + (by - ay) * t / 4, cfg)
                   for t in range(1, 5)):
                continue
            score = best[node] + math.hypot(dr, dc)
            if score < best.get(nxt, math.inf):
                best[nxt] = score
                parent[nxt] = node
                counter += 1
                heapq.heappush(frontier, (score + h(nxt), counter, nxt))
    return []


def select_approach(wh: Warehouse, cfg: RobotConfig, start: tuple[int, int], rack: tuple[int, int]) -> tuple[tuple[int, int] | None, list[tuple[int, int]]]:
    options = []
    for approach in wh.approach_cells(rack, cfg):
        route = astar(wh, cfg, start, approach)
        if route:
            options.append((route_length(wh, route), approach, route))
    if not options:
        return None, []
    options.sort(key=lambda item: item[0])
    return options[0][1], options[0][2]


def route_length(wh: Warehouse, route: list[tuple[int, int]]) -> float:
    if len(route) < 2:
        return 0
    return sum(math.dist(wh.center(a), wh.center(b)) for a, b in zip(route, route[1:]))


@dataclass
class Job:
    task_id: str
    action: str  # INBOUND / OUTBOUND
    sku: str
    product: str
    rack: tuple[int, int]
    status: str = "QUEUED"
    created_at: str = ""
    started_at: str = ""
    completed_at: str = ""
    error: str = ""
    simulated_seconds: float = 0.0
    distance_m: float = 0.0

    def to_dict(self) -> dict:
        item = asdict(self)
        item["rack"] = list(self.rack)
        return item

    @classmethod
    def from_dict(cls, data: dict) -> "Job":
        obj = dict(data)
        obj["rack"] = tuple(obj["rack"])
        return cls(**obj)


class Simulation:
    def __init__(self, warehouse: Warehouse | None = None, cfg: RobotConfig | None = None):
        self.wh = warehouse or Warehouse.demo()
        self.cfg = cfg or RobotConfig()
        self.logs: list[dict] = []
        self.jobs: list[Job] = []
        self.sequence = 0
        self.clock = 0.0
        self.paused = False
        self.message = "Sẵn sàng"
        self.arm_progress = 0.0
        self.arm_action = ""
        self.arm_elapsed = 0.0
        self.active: Job | None = None
        self.mode = "IDLE"
        self.route: list[tuple[int, int]] = []
        self.goal: tuple[int, int] | None = None
        self.waypoint = 0
        self.manual = (0.0, 0.0, 0.0)
        self.target_heading = 0.0
        self.encoders = [0, 0, 0, 0]
        self.encoder_fraction = [0.0] * 4
        self.wheels = (0.0,) * 4
        self.vx = self.vy = self.wz = 0.0
        self.total_distance = 0.0
        self.route_history: list[tuple[float, float]] = []
        self.odom_history: list[tuple[float, float]] = []
        self.last_error = ""
        self._blocked_phase = "PICKUP"
        self.reset_pose()

    def reset_pose(self) -> None:
        home = self.wh.find("home") or self.wh.find("inbound")
        pos = self.wh.center(home) if home else (self.wh.cols * self.wh.resolution / 2, .5)
        self.pose = Pose(*pos, 0.0)
        self.odom = Pose(*pos, 0.0)
        self.route_history = [(self.pose.x, self.pose.y)]
        self.odom_history = [(self.odom.x, self.odom.y)]
        self.vx = self.vy = self.wz = 0.0
        self.wheels = (0.0,) * 4
        self.encoders = [0] * 4
        self.encoder_fraction = [0.0] * 4
        self.total_distance = 0

    def event(self, category: str, details: str, task_id: str = "") -> None:
        self.logs.append({"time": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
                          "sim_time": round(self.clock, 2), "type": category,
                          "task_id": task_id, "details": details})
        self.message = details

    def starting_cell(self) -> tuple[int, int] | None:
        rc = self.wh.grid_at(self.pose.x, self.pose.y)
        if rc and self.wh.walkable(rc, self.cfg):
            return rc
        # Nếu robot đang giữa các ô, tìm ô hợp lệ gần nhất.
        good = [(math.dist(self.wh.center((r, c)), (self.pose.x, self.pose.y)), (r, c))
                for r in range(self.wh.rows) for c in range(self.wh.cols)
                if self.wh.walkable((r, c), self.cfg)]
        return min(good)[1] if good else None

    def plan_to(self, dest: tuple[int, int]) -> bool:
        start = self.starting_cell()
        if start is None:
            self.last_error = "Không có vùng di chuyển hợp lệ"
            return False
        path = astar(self.wh, self.cfg, start, dest)
        if not path:
            self.last_error = "Không tìm thấy đường an toàn đến đích"
            return False
        self.route = path
        self.waypoint = 0 if len(path) == 1 else 1
        self.goal = dest
        self.mode = "AUTO"
        self.last_error = ""
        return True

    def goto(self, rc: tuple[int, int]) -> bool:
        if self.active:
            self.last_error = "Đang thực hiện AS/RS. Không nhận lệnh đi tự do"
            return False
        if not self.plan_to(rc):
            self.event("WARNING", self.last_error)
            return False
        self.event("NAV", f"Đang điều hướng đến ô ({rc[0]+1}, {rc[1]+1})")
        return True

    def on_map_changed(self) -> None:
        if not self.wh.walkable_at(self.pose.x, self.pose.y, self.cfg):
            self.event("WARNING", "Bản đồ đã thay đổi: robot nằm trong vùng cản. Hãy sửa bản đồ hoặc reset vị trí")
            self.mode = "BLOCKED"
            return
        if self.goal is not None and self.mode in ("AUTO", "BLOCKED") and not self.active:
            if self.plan_to(self.goal):
                self.event("NAV", "Đã tính lại đường đi sau thay đổi bản đồ")
            else:
                self.mode = "BLOCKED"
                self.event("WARNING", "Đường đi bị chặn, chờ thay đổi bản đồ")

    def _new_task(self, action: str, sku: str, product: str, rack: tuple[int, int]) -> Job:
        self.sequence += 1
        job = Job(f"T{self.sequence:04d}", action, sku, product, rack,
                  created_at=datetime.now().isoformat(timespec="seconds"))
        self.jobs.append(job)
        self.wh.cell(rack).reserved_by = job.task_id
        self.event("TASK", f"Tạo nhiệm vụ {job.task_id}: {action} {sku}, kệ {rack}", job.task_id)
        return job

    def queue_inbound(self, sku: str, product: str, quantity: int = 1) -> list[Job]:
        sku = sku.strip().upper()
        product = product.strip() or sku
        if not sku or quantity < 1 or quantity > 50:
            raise ValueError("Mã hàng không rỗng, số lượng phải trong 1..50")
        source = self.wh.find("inbound")
        if source is None:
            raise ValueError("Chưa đặt trạm nhập hàng trên bản đồ")
        if not self.wh.walkable(source, self.cfg):
            raise ValueError("Trạm nhập không đủ khoảng trống cho robot")
        scored = []
        for rack in self.wh.racks():
            cell = self.wh.cell(rack)
            if cell.sku or cell.reserved_by:
                continue
            approach, route = select_approach(self.wh, self.cfg, source, rack)
            if approach is not None:
                scored.append((route_length(self.wh, route), rack))
        scored.sort(key=lambda a: a[0])
        if len(scored) < quantity:
            raise ValueError(f"Chỉ còn {len(scored)} ô trống có thể tiếp cận (yêu cầu {quantity})")
        return [self._new_task("INBOUND", sku, product, rack) for _, rack in scored[:quantity]]

    def queue_outbound(self, sku: str, quantity: int = 1) -> list[Job]:
        sku = sku.strip().upper()
        dest = self.wh.find("outbound")
        if dest is None:
            raise ValueError("Chưa đặt trạm xuất hàng trên bản đồ")
        if not self.wh.walkable(dest, self.cfg):
            raise ValueError("Trạm xuất không đủ khoảng trống cho robot")
        scored = []
        for rack in self.wh.racks():
            cell = self.wh.cell(rack)
            if cell.sku.upper() != sku or cell.reserved_by:
                continue
            approach, _ = select_approach(self.wh, self.cfg, dest, rack)
            if approach is not None:
                path = astar(self.wh, self.cfg, approach, dest)
                if path:
                    scored.append((route_length(self.wh, path), rack))
        scored.sort(key=lambda a: a[0])
        if not sku or quantity < 1 or quantity > 50:
            raise ValueError("Mã hàng không rỗng, số lượng phải trong 1..50")
        if len(scored) < quantity:
            raise ValueError(f"Chỉ có {len(scored)} kiện {sku} có thể xuất (yêu cầu {quantity})")
        return [self._new_task("OUTBOUND", sku, self.wh.cell(rack).product, rack)
                for _, rack in scored[:quantity]]

    def _plan_task_destination(self, job: Job, phase: str) -> bool:
        # Phase PICKUP: INBOUND đi trạm nhập; OUTBOUND đi ô tiếp cận kệ.
        # Phase DROPOFF: INBOUND đi tiếp cận kệ; OUTBOUND đi trạm xuất.
        to_rack = (job.action == "OUTBOUND" and phase == "PICKUP") or (job.action == "INBOUND" and phase == "DROPOFF")
        if to_rack:
            start = self.starting_cell()
            if start is None:
                return False
            approach, _ = select_approach(self.wh, self.cfg, start, job.rack)
            if approach is None:
                return False
            dest = approach
        else:
            dest = self.wh.find("inbound" if job.action == "INBOUND" else "outbound")
        if dest is None:
            return False
        return self.plan_to(dest)

    def _start_next(self) -> None:
        if self.active or self.mode == "BLOCKED":
            return
        next_job = next((j for j in self.jobs if j.status == "QUEUED"), None)
        if next_job is None:
            return
        self.active = next_job
        next_job.started_at = datetime.now().isoformat(timespec="seconds")
        next_job.status = "MOVING_PICKUP"
        if not self._plan_task_destination(next_job, "PICKUP"):
            self.mode = "BLOCKED"
            self._blocked_phase = "PICKUP"
            next_job.status = "BLOCKED"
            self.event("WARNING", "Không lập được đường đến vị trí lấy hàng", next_job.task_id)
            return
        self.event("TASK", f"Bắt đầu {next_job.task_id}: đến điểm lấy hàng", next_job.task_id)

    def _reached_goal(self) -> None:
        self.route = []
        self.goal = None
        self.mode = "IDLE"
        self.vx = self.vy = self.wz = 0.0
        if not self.active:
            self.event("NAV", "Đã đến mục tiêu")
            return
        if self.active.status == "MOVING_PICKUP":
            self.active.status = "PICKUP_XYZ"
            self.arm_action = "LẤY HÀNG"
        elif self.active.status == "MOVING_DROPOFF":
            self.active.status = "DROPOFF_XYZ"
            self.arm_action = "ĐẶT HÀNG"
        self.arm_elapsed = 0
        self.arm_progress = 0
        self.event("ARM", f"Mô phỏng cơ cấu X-Y-Z: {self.arm_action}", self.active.task_id)

    def _complete_arm(self) -> None:
        job = self.active
        if not job:
            return
        self.arm_action = ""
        self.arm_progress = 0.0
        if job.status == "PICKUP_XYZ":
            job.status = "MOVING_DROPOFF"
            if not self._plan_task_destination(job, "DROPOFF"):
                job.status = "BLOCKED"
                self._blocked_phase = "DROPOFF"
                self.mode = "BLOCKED"
                self.event("WARNING", "Không có đường đến vị trí trả hàng", job.task_id)
                return
            self.event("TASK", f"{job.task_id}: đã lấy hàng, đến điểm trả", job.task_id)
            return
        if job.status == "DROPOFF_XYZ":
            cell = self.wh.cell(job.rack)
            if job.action == "INBOUND":
                cell.sku, cell.product = job.sku, job.product
            else:
                cell.sku, cell.product = "", ""
            cell.reserved_by = ""
            job.status = "DONE"
            job.completed_at = datetime.now().isoformat(timespec="seconds")
            self.event("SUCCESS", f"Hoàn thành {job.task_id}: {job.action} {job.sku}", job.task_id)
            self.active = None
            self.mode = "IDLE"

    def retry_blocked(self) -> bool:
        if self.mode != "BLOCKED":
            return True
        if not self.wh.walkable_at(self.pose.x, self.pose.y, self.cfg):
            return False
        if self.active:
            job = self.active
            phase = self._blocked_phase
            if self._plan_task_destination(job, phase):
                job.status = "MOVING_" + phase
                self.event("TASK", f"Khôi phục đường đi {job.task_id}", job.task_id)
                return True
            return False
        if self.goal:
            return self.plan_to(self.goal)
        self.mode = "IDLE"
        return True

    def cancel(self, task_id: str) -> None:
        job = next((j for j in self.jobs if j.task_id == task_id), None)
        if job is None or job.status in ("DONE", "CANCELLED"):
            raise ValueError("Nhiệm vụ không tồn tại hoặc đã kết thúc")
        if self.wh.cell(job.rack).reserved_by == job.task_id:
            self.wh.cell(job.rack).reserved_by = ""
        job.status = "CANCELLED"
        job.completed_at = datetime.now().isoformat(timespec="seconds")
        if self.active is job:
            self.active = None
            self.route = []
            self.goal = None
            self.mode = "IDLE"
            self.arm_action = ""
        self.event("TASK", f"Đã hủy {task_id}", task_id)

    def stop_navigation(self) -> None:
        self.route = []
        self.goal = None
        self.manual = (0., 0., 0.)
        if self.active:
            self.cancel(self.active.task_id)
        self.mode = "IDLE"
        self.vx = self.vy = self.wz = 0.0
        self.event("NAV", "Đã dừng chuyển động / hủy nhiệm vụ đang chạy")

    def _control(self) -> tuple[float, float, float]:
        if self.mode == "AUTO" and self.route:
            if self.waypoint >= len(self.route):
                return (0., 0., 0.)
            tx, ty = self.wh.center(self.route[self.waypoint])
            dx, dy = tx - self.pose.x, ty - self.pose.y
            dist = math.hypot(dx, dy)
            if dist < .055:
                self.waypoint += 1
                if self.waypoint >= len(self.route):
                    self._reached_goal()
                    return 0., 0., 0.
                tx, ty = self.wh.center(self.route[self.waypoint])
                dx, dy = tx - self.pose.x, ty - self.pose.y
                dist = math.hypot(dx, dy)
            # Điều khiển holonomic giữ heading bằng 0 để thể hiện cơ chế đi ngang.
            vel = min(.17, 1.3 * dist)
            wx, wy = vel * dx / max(dist, 1e-9), vel * dy / max(dist, 1e-9)
            co, si = math.cos(self.pose.yaw), math.sin(self.pose.yaw)
            bx = co * wx + si * wy
            by = -si * wx + co * wy
            heading_err = wrap_angle(self.target_heading - self.pose.yaw)
            return clamp(bx, -self.cfg.vx_max, self.cfg.vx_max), clamp(by, -self.cfg.vy_max, self.cfg.vy_max), clamp(2 * heading_err, -self.cfg.wz_max, self.cfg.wz_max)
        if self.active or self.mode == "BLOCKED":
            return (0., 0., 0.)
        return self.manual

    def tick(self, dt: float | None = None) -> None:
        if self.paused:
            return
        dt = dt if dt is not None else self.cfg.dt
        if dt <= 0:
            return
        self.clock += dt
        if self.mode == "BLOCKED":
            # Thử lại định kỳ; có thể khôi phục sau khi bỏ vật cản.
            if int(self.clock * 2) != int((self.clock - dt) * 2):
                self.retry_blocked()
        if not self.active and self.mode == "IDLE":
            self._start_next()
        if self.active:
            self.active.simulated_seconds += dt
        if self.active and self.active.status in ("PICKUP_XYZ", "DROPOFF_XYZ"):
            self.arm_elapsed += dt
            self.arm_progress = clamp(self.arm_elapsed / 2.5, 0, 1)
            if self.arm_progress >= 1:
                self._complete_arm()
        target = self._control()
        self.vx += clamp(target[0] - self.vx, -self.cfg.acceleration_x * dt, self.cfg.acceleration_x * dt)
        self.vy += clamp(target[1] - self.vy, -self.cfg.acceleration_y * dt, self.cfg.acceleration_y * dt)
        self.wz += clamp(target[2] - self.wz, -self.cfg.acceleration_w * dt, self.cfg.acceleration_w * dt)
        requested = mecanum_inverse(self.vx, self.vy, self.wz, self.cfg)
        scale = min(1.0, self.cfg.wheel_max_nav / max(max(map(abs, requested)), 1e-9))
        wheels = tuple(w * scale for w in requested)
        vx, vy, wz = mecanum_forward(wheels, self.cfg)
        self.vx, self.vy, self.wz, self.wheels = vx, vy, wz, wheels
        slip = 1.0 - self.cfg.simulated_slip_percent / 100
        c, s = math.cos(self.pose.yaw), math.sin(self.pose.yaw)
        new_x = self.pose.x + (c * vx - s * vy) * dt * slip
        new_y = self.pose.y + (s * vx + c * vy) * dt * slip
        if not self.wh.walkable_at(new_x, new_y, self.cfg):
            self.vx = self.vy = self.wz = 0
            self.wheels = (0.0,) * 4
            self.manual = (0.0,) * 3
            if self.mode == "AUTO":
                self._blocked_phase = ("DROPOFF" if self.active and self.active.status == "MOVING_DROPOFF" else "PICKUP")
                if self.active:
                    self.active.status = "BLOCKED"
                self.mode = "BLOCKED"
                self.event("WARNING", "Dừng vì nguy cơ va chạm: bản đồ hoặc quỹ đạo chưa an toàn", self.active.task_id if self.active else "")
            return
        distance = math.hypot(new_x - self.pose.x, new_y - self.pose.y)
        self.pose.x, self.pose.y = new_x, new_y
        self.pose.yaw = wrap_angle(self.pose.yaw + wz * dt * slip)
        self.total_distance += distance
        if self.active:
            self.active.distance_m += distance
        # Encoder 4x: lượng tử hóa tick (thử nghiệm tính odometry từ encoder, không dùng pose thật).
        wheel_dists = [w * self.cfg.radius * dt for w in wheels]
        quant_dists = []
        for i, d in enumerate(wheel_dists):
            self.encoder_fraction[i] += d * self.cfg.ticks_per_meter
            count = math.trunc(self.encoder_fraction[i])
            self.encoder_fraction[i] -= count
            self.encoders[i] += count
            quant_dists.append(count / self.cfg.ticks_per_meter)
        odom_twist = mecanum_forward(tuple(d / self.cfg.radius for d in quant_dists), self.cfg)
        ovx, ovy, ow = odom_twist
        co, so = math.cos(self.odom.yaw), math.sin(self.odom.yaw)
        self.odom.x += co * ovx - so * ovy
        self.odom.y += so * ovx + co * ovy
        self.odom.yaw = wrap_angle(self.odom.yaw + ow)
        if not self.route_history or math.dist(self.route_history[-1], (self.pose.x, self.pose.y)) > .018:
            self.route_history.append((self.pose.x, self.pose.y))
            self.route_history = self.route_history[-3000:]
            self.odom_history.append((self.odom.x, self.odom.y))
            self.odom_history = self.odom_history[-3000:]

    def save(self, path: str | Path) -> None:
        payload = {"schema_version": 1, "warehouse": self.wh.to_dict(),
                   "robot": asdict(self.cfg), "jobs": [j.to_dict() for j in self.jobs],
                   "logs": self.logs, "sequence": self.sequence}
        Path(path).write_text(json.dumps(payload, indent=2, ensure_ascii=False), encoding="utf-8")

    @classmethod
    def load(cls, path: str | Path) -> "Simulation":
        obj = json.loads(Path(path).read_text(encoding="utf-8"))
        if obj.get("schema_version") != 1:
            raise ValueError("Không hỗ trợ phiên bản file này")
        wh = Warehouse.from_dict(obj["warehouse"])
        cfg = RobotConfig(**obj["robot"])
        cfg.validate()
        sim = cls(wh, cfg)
        sim.jobs = [Job.from_dict(j) for j in obj.get("jobs", [])]
        sim.logs = obj.get("logs", [])
        sim.sequence = int(obj.get("sequence", len(sim.jobs)))
        # Không tự chạy lại phiên đã lưu; giải phóng reservation của tác vụ dở dang.
        for row in wh.cells:
            for cell in row:
                cell.reserved_by = ""
        for j in sim.jobs:
            if j.status not in ("DONE", "CANCELLED"):
                j.status = "CANCELLED"
                j.error = "Đã đóng phiên; nhiệm vụ chưa hoàn thành không được khôi phục tự động"
        sim.event("SYSTEM", f"Đã tải dự án: {Path(path).name}")
        return sim
