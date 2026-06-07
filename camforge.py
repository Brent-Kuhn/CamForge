"""CamForge CNC CAM prototype.

A portable Python desktop CAM app for Windows CNC routing/milling workflows.
It intentionally uses Tkinter plus common scientific packages instead of a
compiled UI stack, so it can run from source with a normal Python install.
"""

from __future__ import annotations

import json
import math
import struct
from dataclasses import asdict, dataclass, field, fields
from pathlib import Path
from tkinter import BOTH, END, HORIZONTAL, LEFT, RIGHT, TOP, Button, DoubleVar, Entry, Frame, Label, Listbox, Menu
from tkinter import StringVar, Text, Tk, Toplevel, filedialog, messagebox, simpledialog, ttk
from typing import Iterable

import numpy as np
from PIL import Image

import matplotlib

matplotlib.use("TkAgg")
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from matplotlib.figure import Figure
from matplotlib.ticker import FixedLocator, FuncFormatter


APP_NAME = "CamForge"
CONFIG_DIR = Path.home() / ".camforge"
CONFIG_FILE = CONFIG_DIR / "libraries.json"
MM_PER_IN = 25.4
BOX_SELECT_MIN_COVERAGE = 0.10
ANCHOR_CHOICES = ["top-left", "top-right", "bottom-left", "bottom-right", "center"]


@dataclass
class Tool:
    name: str
    kind: str = "endmill"
    diameter: float = 3.175
    angle: float = 60.0
    flute_length: float = 20.0
    pass_depth: float = 1.5
    stepover: float = 40.0
    feed: float = 800.0
    plunge: float = 250.0
    spindle: int = 18000


@dataclass
class Machine:
    name: str
    x_min: float = 0.0
    x_max: float = 1265.0
    y_min: float = 0.0
    y_max: float = 1251.0
    z_min: float = -174.0
    z_max: float = 0.0
    rapid_feed: float = 5000.0
    spindle_min: int = 7500
    spindle_max: int = 24000
    spindle_mode: str = "M3"
    coolant: bool = False
    post: str = "grblHAL"
    preamble: str = "G{units_code}\nG90\nG17\nG94\nG54\nG0 Z{safe_z}\nM3 S{spindle}\nG4 P4"
    postamble: str = "G0 Z{safe_z}\nM5\nM9\nM30"


@dataclass
class Stock:
    width: float = 1219.2
    height: float = 1219.2
    thickness: float = 19.05
    zero: str = "top-left"
    safe_z: float = 5.08


@dataclass
class Operation:
    name: str
    op_type: str
    tool: str
    depth: float = -3.0
    stepdown: float = 1.0
    stepover: float = 40.0
    allowance: float = 0.0
    flat_depth: float = -3.0
    boundary: str = "all"
    vector_ids: list[int] = field(default_factory=list)
    tabs_enabled: bool = False
    tab_length: float = 12.0
    tab_thickness: float = 3.0
    enabled: bool = True


@dataclass
class VectorShape:
    kind: str
    points: list[tuple[float, float]]
    closed: bool = False
    layer: str = "0"
    id: int = 0
    name: str = ""
    group_id: int = 0


@dataclass
class MeshModel:
    vertices: np.ndarray = field(default_factory=lambda: np.zeros((0, 3), dtype=float))
    faces: np.ndarray = field(default_factory=lambda: np.zeros((0, 3), dtype=int))
    name: str = ""


@dataclass
class Project:
    file_path: str = ""
    vectors: list[VectorShape] = field(default_factory=list)
    mesh: MeshModel = field(default_factory=MeshModel)
    heightmap: np.ndarray | None = None
    heightmap_path: str = ""
    stock: Stock = field(default_factory=Stock)
    operations: list[Operation] = field(default_factory=list)
    selected_vector_ids: set[int] = field(default_factory=set)
    units: str = "in"
    next_group_id: int = 1
    tiles_x: int = 1
    tiles_y: int = 1


@dataclass
class Toolpath:
    operation: Operation
    moves: list[tuple[str, float, float, float, float]]
    estimate_minutes: float = 0.0


def units_label(units: str) -> str:
    return "in" if units == "in" else "mm"


def feed_units_label(units: str) -> str:
    return "in/min" if units == "in" else "mm/min"


def units_code(units: str) -> str:
    return "20" if units == "in" else "21"


def from_mm(value: float, units: str) -> float:
    return value / MM_PER_IN if units == "in" else value


def to_mm(value: float, units: str) -> float:
    return value * MM_PER_IN if units == "in" else value


def fmt_length(value_mm: float, units: str, precision: int = 3) -> str:
    return f"{from_mm(value_mm, units):.{precision}f} {units_label(units)}"


def fmt_feed(value_mm_min: float, units: str, precision: int = 1) -> str:
    return f"{from_mm(value_mm_min, units):.{precision}f} {feed_units_label(units)}"


def fmt_spindle(value_rpm: int | float) -> str:
    return f"{int(value_rpm)} RPM"


def nice_grid_step(span: float, target_ticks: int = 8) -> float:
    if span <= 0:
        return 1.0
    raw = span / max(target_ticks, 1)
    magnitude = 10 ** math.floor(math.log10(raw))
    for multiple in (1, 2, 2.5, 3, 4, 5, 6, 8, 10):
        step = multiple * magnitude
        if raw <= step:
            return step
    return 10 * magnitude


def nice_ticks(start: float, stop: float, step: float) -> list[float]:
    if step <= 0:
        return [start, stop]
    first = math.ceil(start / step) * step
    ticks = []
    value = first
    while value <= stop + step * 0.001:
        if start - step * 0.001 <= value <= stop + step * 0.001:
            ticks.append(round(value, 10))
        value += step
    if not ticks or abs(ticks[0] - start) > step * 0.01:
        ticks.insert(0, start)
    if abs(ticks[-1] - stop) > step * 0.01:
        ticks.append(stop)
    return ticks


class Libraries:
    def __init__(self) -> None:
        self.tools = [
            Tool("1/4 in Compression - Wood", "endmill", 6.35, pass_depth=4.0, stepover=45, feed=3200, plunge=700, spindle=18000),
            Tool("1/8 in Endmill - Detail", "endmill", 3.175, pass_depth=1.5, stepover=40, feed=1600, plunge=400, spindle=19000),
            Tool("60 deg V-bit - Engrave", "vbit", 0.1, angle=60, pass_depth=2.0, feed=1200, plunge=300, spindle=18000),
            Tool("1/4 in Ballnose - 3D Finish", "ballnose", 6.35, pass_depth=1.5, stepover=10, feed=2200, plunge=500, spindle=18000),
            Tool("1/8 in Single Flute - Plastic/Aluminum", "endmill", 3.175, pass_depth=0.8, stepover=30, feed=700, plunge=150, spindle=12000),
        ]
        self.machines = [Machine("Sienci Labs AltMill MK2 4x4 - 1.5kW ER20")]
        self.load()
        self.ensure_default_profiles()

    def load(self) -> None:
        if not CONFIG_FILE.exists():
            return
        try:
            data = json.loads(CONFIG_FILE.read_text(encoding="utf-8"))
            self.tools = [self.inflate(Tool, item) for item in data.get("tools", [])] or self.tools
            self.machines = [self.inflate(Machine, item) for item in data.get("machines", [])] or self.machines
        except (OSError, json.JSONDecodeError, TypeError):
            pass

    def inflate(self, cls, data: dict[str, object]):
        allowed = {field.name for field in fields(cls)}
        return cls(**{key: value for key, value in data.items() if key in allowed})

    def save(self) -> None:
        CONFIG_DIR.mkdir(exist_ok=True)
        CONFIG_FILE.write_text(
            json.dumps(
                {"tools": [asdict(t) for t in self.tools], "machines": [asdict(m) for m in self.machines]},
                indent=2,
            ),
            encoding="utf-8",
        )

    def tool_by_name(self, name: str) -> Tool:
        return next((tool for tool in self.tools if tool.name == name), self.tools[0])

    def ensure_default_profiles(self) -> None:
        altmill = Machine("Sienci Labs AltMill MK2 4x4 - 1.5kW ER20")
        existing = next((machine for machine in self.machines if "AltMill" in machine.name and "4x4" in machine.name), None)
        if existing is None:
            self.machines.insert(0, altmill)
        else:
            existing.x_max = altmill.x_max
            existing.y_max = altmill.y_max
            existing.z_min = altmill.z_min
            existing.spindle_min = altmill.spindle_min
            existing.spindle_max = altmill.spindle_max
            existing.post = altmill.post
            existing.preamble = altmill.preamble
            existing.postamble = altmill.postamble
            self.machines.remove(existing)
            self.machines.insert(0, existing)
        default_tools = [
            "1/4 in Compression - Wood",
            "1/8 in Endmill - Detail",
            "60 deg V-bit - Engrave",
            "1/4 in Ballnose - 3D Finish",
            "1/8 in Single Flute - Plastic/Aluminum",
        ]
        names = {tool.name for tool in self.tools}
        for tool in [
            Tool("1/4 in Compression - Wood", "endmill", 6.35, pass_depth=4.0, stepover=45, feed=3200, plunge=700, spindle=18000),
            Tool("1/8 in Endmill - Detail", "endmill", 3.175, pass_depth=1.5, stepover=40, feed=1600, plunge=400, spindle=19000),
            Tool("60 deg V-bit - Engrave", "vbit", 0.1, angle=60, pass_depth=2.0, feed=1200, plunge=300, spindle=18000),
            Tool("1/4 in Ballnose - 3D Finish", "ballnose", 6.35, pass_depth=1.5, stepover=10, feed=2200, plunge=500, spindle=18000),
            Tool("1/8 in Single Flute - Plastic/Aluminum", "endmill", 3.175, pass_depth=0.8, stepover=30, feed=700, plunge=150, spindle=12000),
        ]:
            if tool.name not in names:
                self.tools.append(tool)
        self.tools.sort(key=lambda tool: default_tools.index(tool.name) if tool.name in default_tools else 99)


def pairwise_codes(lines: list[str]) -> Iterable[tuple[str, str]]:
    iterator = iter(lines)
    for code in iterator:
        value = next(iterator, "")
        yield code.strip(), value.strip()


def arc_points(cx: float, cy: float, r: float, start: float, end: float, steps: int = 48) -> list[tuple[float, float]]:
    if end < start:
        end += 360
    return [
        (cx + math.cos(math.radians(a)) * r, cy + math.sin(math.radians(a)) * r)
        for a in np.linspace(start, end, max(8, steps))
    ]


def dxf_units_scale(codes: list[tuple[str, str]]) -> tuple[float, str]:
    header_vars: dict[str, str] = {}
    for index, (code, value) in enumerate(codes):
        if code == "9" and value.startswith("$"):
            for next_code, next_value in codes[index + 1 : index + 6]:
                if next_code in {"70", "40", "10", "20"}:
                    header_vars[value] = next_value
                    break
    insunits = int(float(header_vars.get("$INSUNITS", "0") or 0))
    if insunits == 1:
        return MM_PER_IN, "in"
    if insunits == 4:
        return 1.0, "mm"
    measurement = int(float(header_vars.get("$MEASUREMENT", "-1") or -1))
    if measurement == 0:
        return MM_PER_IN, "in"
    return 1.0, "mm"


def scale_shape(shape: VectorShape, scale: float) -> VectorShape:
    if scale == 1.0:
        return shape
    shape.points = [(x * scale, y * scale) for x, y in shape.points]
    return shape


def parse_dxf(path: str) -> list[VectorShape]:
    lines = Path(path).read_text(errors="ignore").splitlines()
    codes = list(pairwise_codes(lines))
    scale, source_units = dxf_units_scale(codes)
    shapes: list[VectorShape] = []
    i = 0
    while i < len(codes):
        code, value = codes[i]
        if code == "0" and value in {"LINE", "LWPOLYLINE", "POLYLINE", "CIRCLE", "ARC"}:
            entity = value
            layer = "0"
            data: dict[str, list[float] | str | int] = {"10": [], "20": [], "30": []}
            i += 1
            while i < len(codes) and codes[i][0] != "0":
                c, v = codes[i]
                if c == "8":
                    layer = v
                elif c in {"10", "20", "11", "21", "40", "50", "51", "70"}:
                    try:
                        data.setdefault(c, []).append(float(v))  # type: ignore[union-attr]
                    except ValueError:
                        pass
                i += 1
            if entity == "LINE":
                x0 = (data.get("10") or [0])[0]  # type: ignore[index]
                y0 = (data.get("20") or [0])[0]  # type: ignore[index]
                x1 = (data.get("11") or [0])[0]  # type: ignore[index]
                y1 = (data.get("21") or [0])[0]  # type: ignore[index]
                shapes.append(scale_shape(VectorShape("line", [(x0, y0), (x1, y1)], False, layer), scale))
            elif entity == "LWPOLYLINE":
                xs = data.get("10") or []  # type: ignore[assignment]
                ys = data.get("20") or []  # type: ignore[assignment]
                flags = int((data.get("70") or [0])[0])  # type: ignore[index]
                shapes.append(scale_shape(VectorShape("polyline", list(zip(xs, ys)), bool(flags & 1), layer), scale))
            elif entity == "CIRCLE":
                cx = (data.get("10") or [0])[0]  # type: ignore[index]
                cy = (data.get("20") or [0])[0]  # type: ignore[index]
                r = (data.get("40") or [1])[0]  # type: ignore[index]
                shapes.append(scale_shape(VectorShape("circle", arc_points(cx, cy, r, 0, 360, 72), True, layer), scale))
            elif entity == "ARC":
                cx = (data.get("10") or [0])[0]  # type: ignore[index]
                cy = (data.get("20") or [0])[0]  # type: ignore[index]
                r = (data.get("40") or [1])[0]  # type: ignore[index]
                start = (data.get("50") or [0])[0]  # type: ignore[index]
                end = (data.get("51") or [360])[0]  # type: ignore[index]
                shapes.append(scale_shape(VectorShape("arc", arc_points(cx, cy, r, start, end), False, layer), scale))
            continue
        i += 1
    for idx, shape in enumerate(shapes, start=1):
        shape.id = idx
        shape.name = f"{shape.layer}:{shape.kind} {idx} ({source_units})"
    return shapes


def parse_obj(path: str) -> MeshModel:
    vertices: list[list[float]] = []
    faces: list[list[int]] = []
    for raw in Path(path).read_text(errors="ignore").splitlines():
        parts = raw.strip().split()
        if not parts:
            continue
        if parts[0] == "v" and len(parts) >= 4:
            vertices.append([float(parts[1]), float(parts[2]), float(parts[3])])
        elif parts[0] == "f" and len(parts) >= 4:
            indices = [int(p.split("/")[0]) - 1 for p in parts[1:]]
            for j in range(1, len(indices) - 1):
                faces.append([indices[0], indices[j], indices[j + 1]])
    return MeshModel(np.array(vertices, dtype=float), np.array(faces, dtype=int), Path(path).name)


def parse_stl(path: str) -> MeshModel:
    data = Path(path).read_bytes()
    vertices: list[list[float]] = []
    faces: list[list[int]] = []
    if data[:5].lower() == b"solid" and b"facet" in data[:500].lower():
        current: list[int] = []
        for raw in data.decode(errors="ignore").splitlines():
            parts = raw.strip().split()
            if parts[:1] == ["vertex"] and len(parts) == 4:
                vertices.append([float(parts[1]), float(parts[2]), float(parts[3])])
                current.append(len(vertices) - 1)
                if len(current) == 3:
                    faces.append(current)
                    current = []
    else:
        count = struct.unpack_from("<I", data, 80)[0]
        offset = 84
        for _ in range(count):
            tri = struct.unpack_from("<12fH", data, offset)
            base = len(vertices)
            vertices.extend([list(tri[3:6]), list(tri[6:9]), list(tri[9:12])])
            faces.append([base, base + 1, base + 2])
            offset += 50
    return MeshModel(np.array(vertices, dtype=float), np.array(faces, dtype=int), Path(path).name)


def bounds_from_vectors(vectors: list[VectorShape]) -> tuple[float, float, float, float]:
    pts = [pt for shape in vectors for pt in shape.points]
    if not pts:
        return 0.0, 0.0, 1.0, 1.0
    xs, ys = zip(*pts)
    return min(xs), min(ys), max(xs), max(ys)


def offset_polyline(points: list[tuple[float, float]], offset: float) -> list[tuple[float, float]]:
    if not points or offset == 0:
        return points
    cx = sum(p[0] for p in points) / len(points)
    cy = sum(p[1] for p in points) / len(points)
    out = []
    for x, y in points:
        dx, dy = x - cx, y - cy
        length = math.hypot(dx, dy) or 1.0
        out.append((x + dx / length * offset, y + dy / length * offset))
    return out


def estimate_time(moves: list[tuple[str, float, float, float, float]]) -> float:
    total = 0.0
    previous = (0.0, 0.0, 0.0)
    for mode, x, y, z, feed in moves:
        distance = math.dist(previous, (x, y, z))
        total += distance / max(feed, 1.0)
        previous = (x, y, z)
    return total


class ToolpathEngine:
    def __init__(self, project: Project, libraries: Libraries):
        self.project = project
        self.libraries = libraries

    def generate_all(self) -> list[Toolpath]:
        return [self.generate(operation) for operation in self.project.operations if operation.enabled]

    def generate(self, operation: Operation) -> Toolpath:
        tool = self.libraries.tool_by_name(operation.tool)
        if operation.op_type == "Heightmap Relief":
            moves = self.heightmap_moves(operation, tool)
        elif operation.op_type in {"3D Rough", "3D Finish"}:
            moves = self.mesh_moves(operation, tool)
        elif operation.op_type == "V-Carve":
            moves = self.vcarve_moves(operation, tool, plug=False)
        elif operation.op_type == "V-Carve Inlay Female":
            moves = self.vcarve_moves(operation, tool, plug=False)
        elif operation.op_type == "V-Carve Inlay Plug":
            moves = self.vcarve_moves(operation, tool, plug=True)
        elif operation.op_type == "Pocket":
            moves = self.pocket_moves(operation, tool)
        else:
            moves = self.profile_moves(operation, tool)
        return Toolpath(operation, moves, estimate_time(moves))

    def operation_vectors(self, operation: Operation) -> list[VectorShape]:
        if not operation.vector_ids:
            return self.project.vectors
        selected = set(operation.vector_ids)
        return [shape for shape in self.project.vectors if shape.id in selected]

    def profile_moves(self, operation: Operation, tool: Tool) -> list[tuple[str, float, float, float, float]]:
        moves = []
        safe = self.project.stock.safe_z
        depth = min(operation.depth, 0)
        step = max(operation.stepdown, 0.1)
        for shape in self.operation_vectors(operation):
            points = offset_polyline(shape.points, operation.allowance + tool.diameter / 2)
            if len(points) < 2:
                continue
            z = -step
            while z >= depth - 0.0001:
                moves.append(("G0", points[0][0], points[0][1], safe, self.libraries.machines[0].rapid_feed))
                moves.append(("G1", points[0][0], points[0][1], max(z, depth), tool.plunge))
                for idx, (x, y) in enumerate(points[1:], start=1):
                    tab_z = self.tab_adjusted_z(operation, points, idx, max(z, depth))
                    moves.append(("G1", x, y, tab_z, tool.feed))
                if shape.closed:
                    moves.append(("G1", points[0][0], points[0][1], max(z, depth), tool.feed))
                moves.append(("G0", points[-1][0], points[-1][1], safe, self.libraries.machines[0].rapid_feed))
                z -= step
        return moves

    def pocket_moves(self, operation: Operation, tool: Tool) -> list[tuple[str, float, float, float, float]]:
        minx, miny, maxx, maxy = bounds_from_vectors(self.operation_vectors(operation))
        safe = self.project.stock.safe_z
        spacing = max(tool.diameter * operation.stepover / 100.0, tool.diameter * 0.1)
        moves = []
        depth = min(operation.depth, 0)
        z = -max(operation.stepdown, 0.1)
        while z >= depth - 0.0001:
            y = miny
            direction = 1
            first = True
            while y <= maxy:
                x0, x1 = (minx, maxx) if direction > 0 else (maxx, minx)
                if first:
                    moves.append(("G0", x0, y, safe, self.libraries.machines[0].rapid_feed))
                    moves.append(("G1", x0, y, max(z, depth), tool.plunge))
                    first = False
                moves.append(("G1", x1, y, max(z, depth), tool.feed))
                y += spacing
                moves.append(("G1", x1, min(y, maxy), max(z, depth), tool.feed))
                direction *= -1
            moves.append(("G0", moves[-1][1], moves[-1][2], safe, self.libraries.machines[0].rapid_feed))
            z -= operation.stepdown
        return moves

    def vcarve_moves(self, operation: Operation, tool: Tool, plug: bool) -> list[tuple[str, float, float, float, float]]:
        angle = math.radians(max(tool.angle, 1.0) / 2)
        safe = self.project.stock.safe_z
        moves = []
        for shape in self.operation_vectors(operation):
            if len(shape.points) < 2:
                continue
            points = offset_polyline(shape.points, -operation.allowance if plug else operation.allowance)
            width_estimate = max(tool.diameter, abs(operation.depth) * math.tan(angle) * 2)
            v_depth = -min(abs(operation.flat_depth), width_estimate / 2 / max(math.tan(angle), 0.001))
            if plug:
                v_depth = abs(operation.depth) + v_depth
            moves.append(("G0", points[0][0], points[0][1], safe, self.libraries.machines[0].rapid_feed))
            moves.append(("G1", points[0][0], points[0][1], v_depth, tool.plunge))
            for x, y in points[1:]:
                moves.append(("G1", x, y, v_depth, tool.feed))
            if shape.closed:
                moves.append(("G1", points[0][0], points[0][1], v_depth, tool.feed))
            moves.append(("G0", points[-1][0], points[-1][1], safe, self.libraries.machines[0].rapid_feed))
        return moves

    def tab_adjusted_z(self, operation: Operation, points: list[tuple[float, float]], index: int, target_z: float) -> float:
        if not operation.tabs_enabled or len(points) < 4 or index <= 0:
            return target_z
        tab_count = max(2, int(sum(math.dist(points[i - 1], points[i]) for i in range(1, len(points))) // 120))
        interval = max(1, len(points) // tab_count)
        if index % interval in {0, 1}:
            return max(target_z, -abs(operation.tab_thickness))
        return target_z

    def heightmap_moves(self, operation: Operation, tool: Tool) -> list[tuple[str, float, float, float, float]]:
        if self.project.heightmap is None:
            return []
        safe = self.project.stock.safe_z
        img = self.project.heightmap
        rows, cols = img.shape
        step = max(tool.diameter * operation.stepover / 100.0, 0.5)
        sx = self.project.stock.width / max(cols - 1, 1)
        sy = self.project.stock.height / max(rows - 1, 1)
        stride_x = max(1, int(step / max(sx, 0.001)))
        stride_y = max(1, int(step / max(sy, 0.001)))
        moves = []
        for r in range(0, rows, stride_y):
            cols_iter = range(0, cols, stride_x) if (r // stride_y) % 2 == 0 else range(cols - 1, -1, -stride_x)
            first = True
            for c in cols_iter:
                x, y = c * sx, r * sy
                z = -float(img[r, c]) * abs(operation.depth)
                if first:
                    moves.append(("G0", x, y, safe, self.libraries.machines[0].rapid_feed))
                    moves.append(("G1", x, y, z, tool.plunge))
                    first = False
                else:
                    moves.append(("G1", x, y, z, tool.feed))
            moves.append(("G0", moves[-1][1], moves[-1][2], safe, self.libraries.machines[0].rapid_feed))
        return moves

    def mesh_moves(self, operation: Operation, tool: Tool) -> list[tuple[str, float, float, float, float]]:
        mesh = self.project.mesh
        if len(mesh.vertices) == 0:
            return []
        minx, miny = mesh.vertices[:, :2].min(axis=0)
        maxx, maxy = mesh.vertices[:, :2].max(axis=0)
        minz, maxz = mesh.vertices[:, 2].min(), mesh.vertices[:, 2].max()
        spacing = max(tool.diameter * operation.stepover / 100.0, 0.5)
        samples = self.sample_mesh_height(spacing)
        if not samples:
            return []
        safe = self.project.stock.safe_z
        moves = []
        for row, points in enumerate(samples):
            ordered = points if row % 2 == 0 else list(reversed(points))
            first = True
            for x, y, zraw in ordered:
                normalized = (zraw - minz) / max(maxz - minz, 0.001)
                target = -abs(operation.depth) * (1 - normalized)
                if operation.op_type == "3D Rough":
                    target = math.ceil(target / max(operation.stepdown, 0.1)) * max(operation.stepdown, 0.1)
                if first:
                    moves.append(("G0", x - minx, y - miny, safe, self.libraries.machines[0].rapid_feed))
                    moves.append(("G1", x - minx, y - miny, target, tool.plunge))
                    first = False
                else:
                    moves.append(("G1", x - minx, y - miny, target, tool.feed))
            moves.append(("G0", moves[-1][1], moves[-1][2], safe, self.libraries.machines[0].rapid_feed))
        return moves

    def sample_mesh_height(self, spacing: float) -> list[list[tuple[float, float, float]]]:
        verts = self.project.mesh.vertices
        if len(verts) == 0:
            return []
        minx, miny = verts[:, :2].min(axis=0)
        maxx, maxy = verts[:, :2].max(axis=0)
        rows = []
        y_values = np.arange(miny, maxy + spacing, spacing)
        for y in y_values:
            row = []
            for x in np.arange(minx, maxx + spacing, spacing):
                distances = np.linalg.norm(verts[:, :2] - np.array([x, y]), axis=1)
                nearest = np.argsort(distances)[:8]
                weights = 1.0 / np.maximum(distances[nearest], 0.001)
                z = float(np.average(verts[nearest, 2], weights=weights))
                row.append((float(x), float(y), z))
            rows.append(row)
        return rows


class GCodeExporter:
    def __init__(self, machine: Machine, stock: Stock, units: str = "in"):
        self.machine = machine
        self.stock = stock
        self.units = units

    def emit(self, paths: list[Toolpath], tile: tuple[int, int] | None = None, tiles: tuple[int, int] = (1, 1)) -> str:
        first_tool = paths[0].operation.tool if paths else ""
        spindle = 18000
        lines = [
            f"(Generated by {APP_NAME})",
            f"(Machine: {self.machine.name})",
            f"(Units: {units_label(self.units)})",
        ]
        for raw in self.machine.preamble.splitlines():
            lines.append(
                raw.format(
                    safe_z=f"{from_mm(self.stock.safe_z, self.units):.4f}",
                    spindle=spindle,
                    tool=first_tool,
                    units_code=units_code(self.units),
                )
            )
        offset_x = offset_y = 0.0
        if tile:
            tx, ty = tile
            tile_w = self.stock.width / tiles[0]
            tile_h = self.stock.height / tiles[1]
            offset_x = tx * tile_w
            offset_y = ty * tile_h
            lines.append(f"(Tile {tx + 1},{ty + 1} offset X{offset_x:.3f} Y{offset_y:.3f})")
        active_spindle = None
        for path in paths:
            lines.append(f"(Operation: {path.operation.name} - {path.operation.op_type})")
            if active_spindle != path.operation.tool:
                lines.append(f"(Tool: {path.operation.tool})")
                active_spindle = path.operation.tool
            for mode, x, y, z, feed in path.moves:
                if x < offset_x or y < offset_y:
                    continue
                lines.append(
                    f"{mode} X{from_mm(x - offset_x, self.units):.4f} "
                    f"Y{from_mm(y - offset_y, self.units):.4f} "
                    f"Z{from_mm(z, self.units):.4f} "
                    f"F{from_mm(feed, self.units):.2f}"
                )
        for raw in self.machine.postamble.splitlines():
            lines.append(raw.format(safe_z=f"{from_mm(self.stock.safe_z, self.units):.4f}"))
        lines.append("")
        return "\n".join(lines)


class EditorDialog(Toplevel):
    def __init__(self, parent: Tk, title: str, fields: dict[str, object], choices: dict[str, list[str]] | None = None):
        super().__init__(parent)
        self.title(title)
        self.configure(bg="#111827")
        self.result: dict[str, object] | None = None
        self.vars: dict[str, StringVar] = {}
        self.choices = choices or {}
        for row, (name, value) in enumerate(fields.items()):
            Label(self, text=name, fg="#d1d5db", bg="#111827").grid(row=row, column=0, sticky="w", padx=12, pady=5)
            var = StringVar(value=str(value))
            if name in self.choices:
                widget = ttk.Combobox(self, textvariable=var, values=self.choices[name], state="readonly")
                widget.grid(row=row, column=1, sticky="ew", padx=12, pady=5)
            else:
                Entry(self, textvariable=var, bg="#1f2937", fg="#f9fafb", insertbackground="#f9fafb").grid(
                    row=row, column=1, sticky="ew", padx=12, pady=5
                )
            self.vars[name] = var
        self.columnconfigure(1, weight=1)
        Button(self, text="Save", command=self.on_save, bg="#16a34a", fg="white").grid(
            row=len(fields), column=0, padx=12, pady=12
        )
        Button(self, text="Cancel", command=self.destroy, bg="#374151", fg="white").grid(
            row=len(fields), column=1, padx=12, pady=12, sticky="e"
        )
        self.transient(parent)
        self.grab_set()

    def on_save(self) -> None:
        self.result = {key: value.get() for key, value in self.vars.items()}
        self.destroy()


class ScaleDialog(Toplevel):
    def __init__(self, parent: Tk, units: str, width: float, height: float):
        super().__init__(parent)
        self.title("Scale Selection")
        self.configure(bg="#111827")
        self.units = units
        self.original_width = width
        self.original_height = height
        self.result: dict[str, object] | None = None
        self.mode_var = StringVar(value="size")
        self.anchor_var = StringVar(value="center")
        self.lock_var = StringVar(value="true")
        self.width_var = StringVar(value=f"{from_mm(width, units):.4f}")
        self.height_var = StringVar(value=f"{from_mm(height, units):.4f}")
        self.x_percent_var = StringVar(value="100.0")
        self.y_percent_var = StringVar(value="100.0")
        self._updating = False

        Label(self, text="mode", fg="#d1d5db", bg="#111827").grid(row=0, column=0, sticky="w", padx=12, pady=5)
        ttk.Combobox(self, textvariable=self.mode_var, values=["size", "percent"], state="readonly").grid(row=0, column=1, sticky="ew", padx=12, pady=5)
        Label(self, text="anchor", fg="#d1d5db", bg="#111827").grid(row=1, column=0, sticky="w", padx=12, pady=5)
        ttk.Combobox(self, textvariable=self.anchor_var, values=ANCHOR_CHOICES, state="readonly").grid(row=1, column=1, sticky="ew", padx=12, pady=5)
        Label(self, text="lock_aspect", fg="#d1d5db", bg="#111827").grid(row=2, column=0, sticky="w", padx=12, pady=5)
        ttk.Combobox(self, textvariable=self.lock_var, values=["true", "false"], state="readonly").grid(row=2, column=1, sticky="ew", padx=12, pady=5)

        self.size_frame = Frame(self, bg="#111827")
        self.percent_frame = Frame(self, bg="#111827")
        self.size_frame.grid(row=3, column=0, columnspan=2, sticky="ew")
        self.percent_frame.grid(row=3, column=0, columnspan=2, sticky="ew")

        Label(self.size_frame, text=f"width ({units_label(units)})", fg="#d1d5db", bg="#111827").grid(row=0, column=0, sticky="w", padx=12, pady=5)
        Entry(self.size_frame, textvariable=self.width_var, bg="#1f2937", fg="#f9fafb", insertbackground="#f9fafb").grid(row=0, column=1, sticky="ew", padx=12, pady=5)
        Label(self.size_frame, text=f"height ({units_label(units)})", fg="#d1d5db", bg="#111827").grid(row=1, column=0, sticky="w", padx=12, pady=5)
        Entry(self.size_frame, textvariable=self.height_var, bg="#1f2937", fg="#f9fafb", insertbackground="#f9fafb").grid(row=1, column=1, sticky="ew", padx=12, pady=5)

        Label(self.percent_frame, text="x percent (%)", fg="#d1d5db", bg="#111827").grid(row=0, column=0, sticky="w", padx=12, pady=5)
        Entry(self.percent_frame, textvariable=self.x_percent_var, bg="#1f2937", fg="#f9fafb", insertbackground="#f9fafb").grid(row=0, column=1, sticky="ew", padx=12, pady=5)
        Label(self.percent_frame, text="y percent (%)", fg="#d1d5db", bg="#111827").grid(row=1, column=0, sticky="w", padx=12, pady=5)
        Entry(self.percent_frame, textvariable=self.y_percent_var, bg="#1f2937", fg="#f9fafb", insertbackground="#f9fafb").grid(row=1, column=1, sticky="ew", padx=12, pady=5)

        Button(self, text="Save", command=self.on_save, bg="#16a34a", fg="white").grid(row=4, column=0, padx=12, pady=12)
        Button(self, text="Cancel", command=self.destroy, bg="#374151", fg="white").grid(row=4, column=1, padx=12, pady=12, sticky="e")
        self.columnconfigure(1, weight=1)
        self.size_frame.columnconfigure(1, weight=1)
        self.percent_frame.columnconfigure(1, weight=1)

        self.mode_var.trace_add("write", lambda *_: self.update_mode())
        self.width_var.trace_add("write", lambda *_: self.sync_size("width"))
        self.height_var.trace_add("write", lambda *_: self.sync_size("height"))
        self.x_percent_var.trace_add("write", lambda *_: self.sync_percent("x"))
        self.y_percent_var.trace_add("write", lambda *_: self.sync_percent("y"))
        self.update_mode()
        self.transient(parent)
        self.grab_set()

    def update_mode(self) -> None:
        if self.mode_var.get() == "size":
            self.percent_frame.grid_remove()
            self.size_frame.grid()
        else:
            self.size_frame.grid_remove()
            self.percent_frame.grid()

    def lock_enabled(self) -> bool:
        return self.lock_var.get().lower() in {"true", "1", "yes", "on"}

    def sync_size(self, source: str) -> None:
        if self._updating or not self.lock_enabled():
            return
        try:
            self._updating = True
            if source == "width":
                width = to_mm(float(self.width_var.get()), self.units)
                height = width * self.original_height / self.original_width
                self.height_var.set(f"{from_mm(height, self.units):.4f}")
            else:
                height = to_mm(float(self.height_var.get()), self.units)
                width = height * self.original_width / self.original_height
                self.width_var.set(f"{from_mm(width, self.units):.4f}")
        except ValueError:
            pass
        finally:
            self._updating = False

    def sync_percent(self, source: str) -> None:
        if self._updating or not self.lock_enabled():
            return
        try:
            self._updating = True
            value = self.x_percent_var.get() if source == "x" else self.y_percent_var.get()
            if source == "x":
                self.y_percent_var.set(value)
            else:
                self.x_percent_var.set(value)
        finally:
            self._updating = False

    def on_save(self) -> None:
        self.result = {
            "mode": self.mode_var.get(),
            "anchor": self.anchor_var.get(),
            "lock_aspect": self.lock_var.get(),
            "width": self.width_var.get(),
            "height": self.height_var.get(),
            "x_percent": self.x_percent_var.get(),
            "y_percent": self.y_percent_var.get(),
        }
        self.destroy()


class CamForgeApp:
    def __init__(self) -> None:
        self.root = Tk()
        self.root.title("CamForge CNC CAM")
        self.root.geometry("1320x820")
        self.root.configure(bg="#0b1120")
        self.libraries = Libraries()
        self.project = Project()
        self.current_paths: list[Toolpath] = []
        self.sim_index = 0
        self.sim_playing = False
        self.view_mode = StringVar(value="2D Design")
        self.workflow_step = StringVar(value="1 Import")
        self.sim_progress = DoubleVar(value=0)
        self.units_var = StringVar(value=self.project.units)
        self.tool_var = StringVar(value=self.libraries.tools[0].name)
        self.machine_var = StringVar(value=self.libraries.machines[0].name)
        self.status_var = StringVar(value="Ready")
        self.mouse_action = ""
        self.mouse_start: tuple[float, float] | None = None
        self.mouse_last: tuple[float, float] | None = None
        self.pan_start_screen: tuple[float, float] | None = None
        self.pan_start_limits: tuple[tuple[float, float], tuple[float, float], tuple[float, float] | None] | None = None
        self.drag_start_points: dict[int, list[tuple[float, float]]] = {}
        self.drag_select_start: tuple[float, float] | None = None
        self.updating_features = False
        self.undo_stack: list[dict[str, object]] = []
        self.redo_stack: list[dict[str, object]] = []
        self.pending_drag_snapshot: dict[str, object] | None = None
        self.view_states: dict[str, dict[str, object]] = {}
        self.last_selected_vector_id: int | None = None
        self.build_style()
        self.build_menu()
        self.build_layout()
        self.refresh_all()

    def build_style(self) -> None:
        style = ttk.Style()
        style.theme_use("clam")
        style.configure("TFrame", background="#0b1120")
        style.configure("Panel.TFrame", background="#111827")
        style.configure("TLabel", background="#0b1120", foreground="#d1d5db")
        style.configure("Panel.TLabel", background="#111827", foreground="#d1d5db")
        style.configure("Accent.TButton", background="#2563eb", foreground="#ffffff", borderwidth=0)
        style.configure("TButton", background="#1f2937", foreground="#f9fafb", borderwidth=0, padding=7)
        style.configure("TCombobox", fieldbackground="#1f2937", background="#1f2937", foreground="#f9fafb")
        style.map("TButton", background=[("active", "#374151")])

    def build_menu(self) -> None:
        menu = Menu(self.root, bg="#111827", fg="#f9fafb")
        file_menu = Menu(menu, tearoff=False, bg="#111827", fg="#f9fafb")
        file_menu.add_command(label="Import DXF...", command=self.import_dxf)
        file_menu.add_command(label="Import STL/STEP...", command=self.import_mesh)
        file_menu.add_command(label="Import Heightmap...", command=self.import_heightmap)
        file_menu.add_separator()
        file_menu.add_command(label="Export All G-code...", command=self.export_all)
        file_menu.add_command(label="Export Operations Separately...", command=self.export_separate)
        file_menu.add_command(label="Export Tiles...", command=self.export_tiles)
        file_menu.add_separator()
        file_menu.add_command(label="Exit", command=self.root.destroy)
        menu.add_cascade(label="File", menu=file_menu)
        edit_menu = Menu(menu, tearoff=False, bg="#111827", fg="#f9fafb")
        edit_menu.add_command(label="Undo Vector Edit\tCtrl+Z", command=self.undo_vector_edit)
        edit_menu.add_command(label="Redo Vector Edit\tCtrl+Y", command=self.redo_vector_edit)
        menu.add_cascade(label="Edit", menu=edit_menu)
        options_menu = Menu(menu, tearoff=False, bg="#111827", fg="#f9fafb")
        options_menu.add_radiobutton(label="Units: inches", variable=self.units_var, value="in", command=self.set_units)
        options_menu.add_radiobutton(label="Units: millimeters", variable=self.units_var, value="mm", command=self.set_units)
        menu.add_cascade(label="Options", menu=options_menu)
        libraries_menu = Menu(menu, tearoff=False, bg="#111827", fg="#f9fafb")
        libraries_menu.add_command(label="Tool Library", command=self.open_tool_library)
        libraries_menu.add_command(label="Machine Profiles", command=self.open_machine_library)
        menu.add_cascade(label="Libraries", menu=libraries_menu)
        self.root.config(menu=menu)
        self.root.bind("<Control-z>", lambda _event: self.undo_vector_edit())
        self.root.bind("<Control-y>", lambda _event: self.redo_vector_edit())

    def build_layout(self) -> None:
        left = ttk.Frame(self.root, style="Panel.TFrame", width=300)
        center = ttk.Frame(self.root)
        right = ttk.Frame(self.root, style="Panel.TFrame", width=340)
        left.pack(side=LEFT, fill="y", padx=(10, 6), pady=10)
        center.pack(side=LEFT, fill=BOTH, expand=True, padx=6, pady=10)
        right.pack(side=RIGHT, fill="y", padx=(6, 10), pady=10)

        self.build_left(left)
        self.build_center(center)
        self.build_right(right)

        status = Label(self.root, textvariable=self.status_var, anchor="w", bg="#020617", fg="#94a3b8")
        status.pack(side="bottom", fill="x")

    def section(self, parent: Frame, title: str) -> ttk.Frame:
        box = ttk.Frame(parent, style="Panel.TFrame")
        Label(box, text=title, bg="#111827", fg="#f8fafc", font=("Segoe UI", 12, "bold")).pack(anchor="w", pady=(10, 5))
        return box

    def build_left(self, parent: ttk.Frame) -> None:
        header = Label(parent, text="CamForge", bg="#111827", fg="#38bdf8", font=("Segoe UI", 22, "bold"))
        header.pack(anchor="w", padx=14, pady=(12, 2))
        Label(parent, text="2D / 2.5D / 3D CAM", bg="#111827", fg="#94a3b8").pack(anchor="w", padx=16)

        tabs = ttk.Notebook(parent)
        tabs.pack(fill=BOTH, expand=True, padx=10, pady=(10, 4))
        setup_tab = ttk.Frame(tabs, style="Panel.TFrame")
        toolpath_tab = ttk.Frame(tabs, style="Panel.TFrame")
        simulate_tab = ttk.Frame(tabs, style="Panel.TFrame")
        export_tab = ttk.Frame(tabs, style="Panel.TFrame")
        tabs.add(setup_tab, text="Setup")
        tabs.add(toolpath_tab, text="Toolpath")
        tabs.add(simulate_tab, text="Simulate")
        tabs.add(export_tab, text="Export")

        files = self.section(setup_tab, "Import")
        files.pack(fill="x", padx=14)
        for label, command in [
            ("DXF Vector", self.import_dxf),
            ("STL / STEP Model", self.import_mesh),
            ("Heightmap Image", self.import_heightmap),
        ]:
            ttk.Button(files, text=label, command=command).pack(fill="x", pady=3)

        features = self.section(setup_tab, "Feature Selection")
        features.pack(fill=BOTH, expand=True, padx=14)
        self.features_list = Listbox(
            features,
            bg="#020617",
            fg="#f9fafb",
            selectbackground="#2563eb",
            height=10,
            selectmode="extended",
            exportselection=False,
        )
        self.features_list.pack(fill=BOTH, expand=True, pady=4)
        self.features_list.bind("<<ListboxSelect>>", self.on_feature_list_select)
        feature_buttons = ttk.Frame(features, style="Panel.TFrame")
        feature_buttons.pack(fill="x")
        ttk.Button(feature_buttons, text="All", command=self.select_all_vectors).pack(side=LEFT, expand=True, fill="x", padx=2)
        ttk.Button(feature_buttons, text="None", command=self.clear_vector_selection).pack(side=LEFT, expand=True, fill="x", padx=2)

        transform = self.section(setup_tab, "Vector Controls")
        transform.pack(fill="x", padx=14)
        row1 = ttk.Frame(transform, style="Panel.TFrame")
        row1.pack(fill="x", pady=2)
        ttk.Button(row1, text="Move", command=self.show_move_inspector).pack(side=LEFT, expand=True, fill="x", padx=2)
        ttk.Button(row1, text="Scale", command=self.show_scale_inspector).pack(side=LEFT, expand=True, fill="x", padx=2)
        row2 = ttk.Frame(transform, style="Panel.TFrame")
        row2.pack(fill="x", pady=2)
        ttk.Button(row2, text="Mirror", command=self.show_mirror_inspector).pack(side=LEFT, expand=True, fill="x", padx=2)
        ttk.Button(row2, text="Rotate", command=self.show_rotate_inspector).pack(side=LEFT, expand=True, fill="x", padx=2)
        row3 = ttk.Frame(transform, style="Panel.TFrame")
        row3.pack(fill="x", pady=2)
        ttk.Button(row3, text="Group", command=self.group_selection).pack(side=LEFT, expand=True, fill="x", padx=2)
        ttk.Button(row3, text="Ungroup", command=self.ungroup_selection).pack(side=LEFT, expand=True, fill="x", padx=2)

        toolpath_box = self.section(toolpath_tab, "Toolpath")
        toolpath_box.pack(fill="x", padx=14)
        ttk.Button(toolpath_box, text="New From Selection", command=self.add_operation).pack(fill="x", pady=3)
        ttk.Button(toolpath_box, text="Calculate Toolpaths", command=self.generate_paths).pack(fill="x", pady=3)
        ttk.Button(toolpath_box, text="Clear Preview", command=self.clear_paths).pack(fill="x", pady=3)

        simulate_box = self.section(simulate_tab, "Simulation")
        simulate_box.pack(fill="x", padx=14)
        ttk.Button(simulate_box, text="2D Design View", command=lambda: self.set_view_mode("2D Design")).pack(fill="x", pady=3)
        ttk.Button(simulate_box, text="3D Preview", command=lambda: self.set_view_mode("3D Preview")).pack(fill="x", pady=3)
        ttk.Button(simulate_box, text="Simulation View", command=lambda: self.set_view_mode("Simulation")).pack(fill="x", pady=3)
        ttk.Button(simulate_box, text="Play / Pause", command=self.sim_toggle).pack(fill="x", pady=3)

        export_box = self.section(export_tab, "Export")
        export_box.pack(fill="x", padx=14)
        ttk.Button(export_box, text="Export All G-code", command=self.export_all).pack(fill="x", pady=3)
        ttk.Button(export_box, text="Export Separately", command=self.export_separate).pack(fill="x", pady=3)
        ttk.Button(export_box, text="Export Tiles", command=self.export_tiles).pack(fill="x", pady=3)

        stock = self.section(parent, "Job Setup")
        stock.pack(fill="x", padx=14)
        self.stock_text = Label(stock, text="", bg="#111827", fg="#d1d5db", justify=LEFT)
        self.stock_text.pack(anchor="w", pady=3)
        ttk.Button(stock, text="Edit Stock", command=self.show_stock_inspector).pack(fill="x", pady=3)
        ttk.Button(stock, text="Tiling", command=self.show_tiling_inspector).pack(fill="x", pady=3)

    def build_center(self, parent: ttk.Frame) -> None:
        toolbar = ttk.Frame(parent)
        toolbar.pack(side=TOP, fill="x", pady=(0, 8))
        for mode in ["2D Design", "3D Preview", "Simulation"]:
            ttk.Radiobutton(toolbar, text=mode, variable=self.view_mode, value=mode, command=self.draw_preview).pack(side=LEFT, padx=3)
        ttk.Button(toolbar, text="Top", command=lambda: self.set_camera(90, -90)).pack(side=LEFT, padx=3)
        ttk.Button(toolbar, text="Iso", command=lambda: self.set_camera(35, -45)).pack(side=LEFT, padx=3)
        ttk.Button(toolbar, text="Generate", style="Accent.TButton", command=self.generate_paths).pack(side=LEFT, padx=12)
        ttk.Button(toolbar, text="Post", command=self.export_all).pack(side=LEFT, padx=3)

        self.figure = Figure(figsize=(7, 5), dpi=100, facecolor="#0b1120")
        self.figure.subplots_adjust(left=0.04, right=0.99, bottom=0.06, top=0.99)
        self.ax = self.figure.add_subplot(111)
        self.ax.set_facecolor("#0f172a")
        self.canvas = FigureCanvasTkAgg(self.figure, master=parent)
        self.canvas.get_tk_widget().pack(fill=BOTH, expand=True)
        self.canvas.mpl_connect("button_press_event", self.on_mouse_press)
        self.canvas.mpl_connect("button_release_event", self.on_mouse_release)
        self.canvas.mpl_connect("motion_notify_event", self.on_mouse_motion)
        self.canvas.mpl_connect("scroll_event", self.on_mouse_scroll)

        self.simbar = ttk.Frame(parent)
        for label, command in [
            ("|<", self.sim_rewind),
            ("<", self.sim_back),
            ("Play/Pause", self.sim_toggle),
            (">", self.sim_forward),
            (">|", self.sim_end),
        ]:
            ttk.Button(self.simbar, text=label, command=command).pack(side=LEFT, padx=2)
        ttk.Scale(self.simbar, from_=0, to=100, orient=HORIZONTAL, variable=self.sim_progress, command=self.on_sim_slider).pack(
            side=LEFT, fill="x", expand=True, padx=8
        )

        self.gcode_preview = Text(parent, height=1, bg="#020617", fg="#a7f3d0", insertbackground="#f9fafb")

    def build_right(self, parent: ttk.Frame) -> None:
        self.inspector_title = Label(parent, text="Inspector", bg="#111827", fg="#f8fafc", font=("Segoe UI", 16, "bold"))
        self.inspector_title.pack(anchor="w", padx=14, pady=(12, 8))
        self.inspector_body = ttk.Frame(parent, style="Panel.TFrame")
        self.inspector_body.pack(fill=BOTH, expand=True, padx=14, pady=(0, 14))
        self.show_project_inspector()

    def refresh_all(self) -> None:
        units = self.project.units
        self.stock_text.config(
            text=(
                f"{fmt_length(self.project.stock.width, units)} x {fmt_length(self.project.stock.height, units)} x {fmt_length(self.project.stock.thickness, units)}\n"
                f"Safe Z: {fmt_length(self.project.stock.safe_z, units)}\n"
                f"Tiles: {self.project.tiles_x} x {self.project.tiles_y}"
            )
        )
        self.refresh_feature_list()
        self.update_report()
        self.draw_preview()

    def refresh_feature_list(self) -> None:
        if not hasattr(self, "features_list"):
            return
        self.updating_features = True
        self.features_list.delete(0, END)
        for shape in self.project.vectors:
            state = "[x]" if shape.id in self.project.selected_vector_ids else "[ ]"
            closed = "closed" if shape.closed else "open"
            self.features_list.insert(END, f"{state} {shape.id:03d} {shape.layer} {shape.kind} {closed}")
            if shape.id in self.project.selected_vector_ids:
                self.features_list.selection_set(END)
        self.updating_features = False

    def on_feature_list_select(self, _event=None) -> None:
        if self.updating_features:
            return
        selected = set()
        selection = self.features_list.curselection()
        for index in selection:
            if 0 <= index < len(self.project.vectors):
                selected.add(self.project.vectors[index].id)
        self.project.selected_vector_ids = selected
        if selection:
            self.last_selected_vector_id = self.project.vectors[selection[-1]].id
        self.workflow_step.set("2 Select")
        self.draw_preview()

    def select_all_vectors(self) -> None:
        self.project.selected_vector_ids = {shape.id for shape in self.project.vectors}
        self.last_selected_vector_id = self.project.vectors[-1].id if self.project.vectors else None
        self.refresh_all()

    def clear_vector_selection(self) -> None:
        self.project.selected_vector_ids.clear()
        self.last_selected_vector_id = None
        self.refresh_all()

    def vector_history_snapshot(self) -> dict[str, object]:
        return {
            "vectors": [
                {
                    "kind": shape.kind,
                    "points": list(shape.points),
                    "closed": shape.closed,
                    "layer": shape.layer,
                    "id": shape.id,
                    "name": shape.name,
                    "group_id": shape.group_id,
                }
                for shape in self.project.vectors
            ],
            "selected": set(self.project.selected_vector_ids),
            "next_group_id": self.project.next_group_id,
        }

    def restore_vector_history(self, snapshot: dict[str, object]) -> None:
        self.project.vectors = [
            VectorShape(
                kind=str(item["kind"]),
                points=[tuple(point) for point in item["points"]],
                closed=bool(item["closed"]),
                layer=str(item["layer"]),
                id=int(item["id"]),
                name=str(item["name"]),
                group_id=int(item["group_id"]),
            )
            for item in snapshot["vectors"]
        ]
        self.project.selected_vector_ids = set(snapshot["selected"])
        self.project.next_group_id = int(snapshot["next_group_id"])
        self.current_paths = []
        self.gcode_preview.delete("1.0", END)
        self.refresh_all()

    def push_vector_undo(self) -> None:
        self.undo_stack.append(self.vector_history_snapshot())
        self.redo_stack.clear()

    def undo_vector_edit(self) -> None:
        if not self.undo_stack:
            self.status_var.set("No vector edit to undo")
            return
        self.redo_stack.append(self.vector_history_snapshot())
        self.restore_vector_history(self.undo_stack.pop())
        self.status_var.set("Undid vector edit")

    def redo_vector_edit(self) -> None:
        if not self.redo_stack:
            self.status_var.set("No vector edit to redo")
            return
        self.undo_stack.append(self.vector_history_snapshot())
        self.restore_vector_history(self.redo_stack.pop())
        self.status_var.set("Redid vector edit")

    def selected_shapes(self, selected_ids: set[int] | None = None) -> list[VectorShape]:
        selected = selected_ids if selected_ids is not None else self.project.selected_vector_ids
        return [shape for shape in self.project.vectors if shape.id in selected]

    def selected_bounds(self, selected_ids: set[int] | None = None) -> tuple[float, float, float, float] | None:
        shapes = self.selected_shapes(selected_ids)
        if not shapes:
            messagebox.showwarning(APP_NAME, "Select one or more vectors first.")
            return None
        return bounds_from_vectors(shapes)

    def anchor_point(self, bounds: tuple[float, float, float, float], anchor: str) -> tuple[float, float]:
        minx, miny, maxx, maxy = bounds
        cx = (minx + maxx) / 2
        cy = (miny + maxy) / 2
        anchors = {
            "bottom-left": (minx, miny),
            "bottom-right": (maxx, miny),
            "center": (cx, cy),
            "top-left": (minx, maxy),
            "top-right": (maxx, maxy),
        }
        return anchors.get(anchor, anchors["bottom-left"])

    def transform_selected_points(self, transform, selected_ids: set[int] | None = None) -> None:
        for shape in self.selected_shapes(selected_ids):
            shape.points = [transform(x, y) for x, y in shape.points]
        if selected_ids is not None:
            self.project.selected_vector_ids = set(selected_ids)
        self.current_paths = []
        self.gcode_preview.delete("1.0", END)
        self.refresh_all()

    def move_selection_dialog(self) -> None:
        selected_ids = set(self.project.selected_vector_ids)
        bounds = self.selected_bounds(selected_ids)
        if bounds is None:
            return
        units = self.project.units
        ax, ay = self.anchor_point(bounds, "bottom-left")
        fields = {
            "anchor": "bottom-left",
            f"x ({units_label(units)})": from_mm(ax, units),
            f"y ({units_label(units)})": from_mm(ay, units),
        }
        dialog = EditorDialog(self.root, "Move Selection", fields, {"anchor": ANCHOR_CHOICES})
        self.root.wait_window(dialog)
        if not dialog.result:
            return
        bounds = self.selected_bounds(selected_ids)
        if bounds is None:
            return
        anchor = str(dialog.result["anchor"])
        current_x, current_y = self.anchor_point(bounds, anchor)
        target_x = to_mm(float(dialog.result[f"x ({units_label(units)})"]), units)
        target_y = to_mm(float(dialog.result[f"y ({units_label(units)})"]), units)
        dx, dy = target_x - current_x, target_y - current_y
        self.transform_selected_points(lambda x, y: (x + dx, y + dy), selected_ids)

    def scale_selection_dialog(self) -> None:
        selected_ids = set(self.project.selected_vector_ids)
        bounds = self.selected_bounds(selected_ids)
        if bounds is None:
            return
        minx, miny, maxx, maxy = bounds
        width = max(maxx - minx, 0.001)
        height = max(maxy - miny, 0.001)
        units = self.project.units
        dialog = ScaleDialog(self.root, units, width, height)
        self.root.wait_window(dialog)
        if not dialog.result:
            return
        bounds = self.selected_bounds(selected_ids)
        if bounds is None:
            return
        minx, miny, maxx, maxy = bounds
        width = max(maxx - minx, 0.001)
        height = max(maxy - miny, 0.001)
        anchor = str(dialog.result["anchor"])
        ox, oy = self.anchor_point(bounds, anchor)
        if dialog.result["mode"] == "percent":
            sx = float(dialog.result["x_percent"]) / 100.0
            sy = float(dialog.result["y_percent"]) / 100.0
        else:
            target_w = to_mm(float(dialog.result["width"]), units)
            target_h = to_mm(float(dialog.result["height"]), units)
            sx = target_w / width
            sy = target_h / height
        self.transform_selected_points(lambda x, y: (ox + (x - ox) * sx, oy + (y - oy) * sy), selected_ids)

    def mirror_selection_dialog(self) -> None:
        selected_ids = set(self.project.selected_vector_ids)
        bounds = self.selected_bounds(selected_ids)
        if bounds is None:
            return
        fields = {"axis": "x", "anchor": "center"}
        dialog = EditorDialog(self.root, "Mirror Selection", fields, {"axis": ["x", "y"], "anchor": ANCHOR_CHOICES})
        self.root.wait_window(dialog)
        if not dialog.result:
            return
        ox, oy = self.anchor_point(bounds, str(dialog.result["anchor"]))
        axis = str(dialog.result["axis"]).lower()
        if axis.startswith("y"):
            self.transform_selected_points(lambda x, y: (2 * ox - x, y), selected_ids)
        else:
            self.transform_selected_points(lambda x, y: (x, 2 * oy - y), selected_ids)

    def rotate_selection_dialog(self) -> None:
        selected_ids = set(self.project.selected_vector_ids)
        bounds = self.selected_bounds(selected_ids)
        if bounds is None:
            return
        fields = {"angle (deg)": 90.0, "anchor": "center"}
        dialog = EditorDialog(self.root, "Rotate Selection", fields, {"anchor": ANCHOR_CHOICES})
        self.root.wait_window(dialog)
        if not dialog.result:
            return
        angle = math.radians(float(dialog.result["angle (deg)"]))
        ox, oy = self.anchor_point(bounds, str(dialog.result["anchor"]))
        cos_a, sin_a = math.cos(angle), math.sin(angle)
        self.transform_selected_points(
            lambda x, y: (ox + (x - ox) * cos_a - (y - oy) * sin_a, oy + (x - ox) * sin_a + (y - oy) * cos_a),
            selected_ids,
        )

    def group_selection(self) -> None:
        shapes = self.selected_shapes()
        if len(shapes) < 2:
            messagebox.showwarning(APP_NAME, "Select at least two vectors to group.")
            return
        self.push_vector_undo()
        group_id = self.project.next_group_id
        self.project.next_group_id += 1
        for shape in shapes:
            shape.group_id = group_id
        self.refresh_all()

    def ungroup_selection(self) -> None:
        if not self.selected_shapes():
            messagebox.showwarning(APP_NAME, "Select one or more vectors first.")
            return
        self.push_vector_undo()
        for shape in self.selected_shapes():
            shape.group_id = 0
        self.refresh_all()

    def set_units(self) -> None:
        self.project.units = self.units_var.get()
        self.current_paths = []
        self.gcode_preview.delete("1.0", END)
        self.status_var.set(f"Units set to {units_label(self.project.units)}")
        self.refresh_all()

    def set_view_mode(self, mode: str) -> None:
        self.view_mode.set(mode)
        self.draw_preview()

    def clear_inspector(self, title: str) -> None:
        self.inspector_title.config(text=title)
        for child in self.inspector_body.winfo_children():
            child.destroy()

    def inspector_label(self, text: str) -> None:
        Label(self.inspector_body, text=text, bg="#111827", fg="#cbd5e1", justify=LEFT, anchor="w", wraplength=300).pack(fill="x", pady=(0, 8))

    def inspector_field(self, label: str, value: object, choices: list[str] | None = None) -> StringVar:
        row = ttk.Frame(self.inspector_body, style="Panel.TFrame")
        row.pack(fill="x", pady=4)
        Label(row, text=label, bg="#111827", fg="#d1d5db", width=16, anchor="w").pack(side=LEFT)
        var = StringVar(value=str(value))
        if choices:
            ttk.Combobox(row, textvariable=var, values=choices, state="readonly").pack(side=LEFT, fill="x", expand=True)
        else:
            Entry(row, textvariable=var, bg="#1f2937", fg="#f9fafb", insertbackground="#f9fafb").pack(side=LEFT, fill="x", expand=True)
        return var

    def inspector_button(self, text: str, command, accent: bool = False) -> None:
        style = "Accent.TButton" if accent else "TButton"
        ttk.Button(self.inspector_body, text=text, command=command, style=style).pack(fill="x", pady=5)

    def show_project_inspector(self) -> None:
        self.clear_inspector("Inspector")
        machine = self.libraries.machines[0]
        units = self.project.units
        self.inspector_label(
            f"Machine: {machine.name}\n"
            f"Travel: X {fmt_length(machine.x_max, units)}, Y {fmt_length(machine.y_max, units)}, Z {fmt_length(abs(machine.z_min), units)}\n"
            f"Post: {machine.post}\n"
            f"Selected vectors: {len(self.project.selected_vector_ids)}\n"
            f"Operations: {len(self.project.operations)}"
        )

    def show_move_inspector(self) -> None:
        selected_ids = set(self.project.selected_vector_ids)
        bounds = self.selected_bounds(selected_ids)
        if bounds is None:
            return
        units = self.project.units
        ax, ay = self.anchor_point(bounds, "bottom-left")
        self.clear_inspector("Move")
        self.inspector_label("Place the selected vectors by moving the chosen anchor point to the entered X/Y coordinate.")
        anchor_var = self.inspector_field("anchor", "bottom-left", ANCHOR_CHOICES)
        x_var = self.inspector_field(f"x ({units_label(units)})", f"{from_mm(ax, units):.4f}")
        y_var = self.inspector_field(f"y ({units_label(units)})", f"{from_mm(ay, units):.4f}")

        def apply_move() -> None:
            current_bounds = self.selected_bounds(selected_ids)
            if current_bounds is None:
                return
            current_x, current_y = self.anchor_point(current_bounds, anchor_var.get())
            target_x = to_mm(float(x_var.get()), units)
            target_y = to_mm(float(y_var.get()), units)
            dx, dy = target_x - current_x, target_y - current_y
            self.push_vector_undo()
            self.transform_selected_points(lambda x, y: (x + dx, y + dy), selected_ids)
            self.show_move_inspector()

        self.inspector_button("Apply Move", apply_move, True)

    def show_scale_inspector(self) -> None:
        selected_ids = set(self.project.selected_vector_ids)
        bounds = self.selected_bounds(selected_ids)
        if bounds is None:
            return
        units = self.project.units
        minx, miny, maxx, maxy = bounds
        width = max(maxx - minx, 0.001)
        height = max(maxy - miny, 0.001)
        self.clear_inspector("Scale")
        self.inspector_label("Scale the selected vectors by exact size or percentage.")
        mode_var = self.inspector_field("mode", "size", ["size", "percent"])
        anchor_var = self.inspector_field("anchor", "center", ANCHOR_CHOICES)
        lock_var = self.inspector_field("lock aspect", "true", ["true", "false"])
        fields_frame = ttk.Frame(self.inspector_body, style="Panel.TFrame")
        fields_frame.pack(fill="x")
        vars_by_name: dict[str, StringVar] = {}
        updating = {"active": False}

        def rebuild_fields(*_args) -> None:
            for child in fields_frame.winfo_children():
                child.destroy()
            vars_by_name.clear()

            def add_local(label: str, value: object) -> StringVar:
                row = ttk.Frame(fields_frame, style="Panel.TFrame")
                row.pack(fill="x", pady=4)
                Label(row, text=label, bg="#111827", fg="#d1d5db", width=16, anchor="w").pack(side=LEFT)
                var = StringVar(value=str(value))
                Entry(row, textvariable=var, bg="#1f2937", fg="#f9fafb", insertbackground="#f9fafb").pack(side=LEFT, fill="x", expand=True)
                vars_by_name[label] = var
                return var

            if mode_var.get() == "size":
                w_var = add_local(f"width ({units_label(units)})", f"{from_mm(width, units):.4f}")
                h_var = add_local(f"height ({units_label(units)})", f"{from_mm(height, units):.4f}")

                def sync(source: str) -> None:
                    if updating["active"] or lock_var.get() != "true":
                        return
                    try:
                        updating["active"] = True
                        if source == "w":
                            new_w = to_mm(float(w_var.get()), units)
                            h_var.set(f"{from_mm(new_w * height / width, units):.4f}")
                        else:
                            new_h = to_mm(float(h_var.get()), units)
                            w_var.set(f"{from_mm(new_h * width / height, units):.4f}")
                    except ValueError:
                        pass
                    finally:
                        updating["active"] = False

                w_var.trace_add("write", lambda *_: sync("w"))
                h_var.trace_add("write", lambda *_: sync("h"))
            else:
                xp_var = add_local("x percent (%)", "100.0")
                yp_var = add_local("y percent (%)", "100.0")

                def sync_percent(source: str) -> None:
                    if updating["active"] or lock_var.get() != "true":
                        return
                    updating["active"] = True
                    if source == "x":
                        yp_var.set(xp_var.get())
                    else:
                        xp_var.set(yp_var.get())
                    updating["active"] = False

                xp_var.trace_add("write", lambda *_: sync_percent("x"))
                yp_var.trace_add("write", lambda *_: sync_percent("y"))

        mode_var.trace_add("write", rebuild_fields)
        lock_var.trace_add("write", rebuild_fields)
        rebuild_fields()

        def apply_scale() -> None:
            current_bounds = self.selected_bounds(selected_ids)
            if current_bounds is None:
                return
            minx2, miny2, maxx2, maxy2 = current_bounds
            cur_w = max(maxx2 - minx2, 0.001)
            cur_h = max(maxy2 - miny2, 0.001)
            ox, oy = self.anchor_point(current_bounds, anchor_var.get())
            if mode_var.get() == "size":
                sx = to_mm(float(vars_by_name[f"width ({units_label(units)})"].get()), units) / cur_w
                sy = to_mm(float(vars_by_name[f"height ({units_label(units)})"].get()), units) / cur_h
            else:
                sx = float(vars_by_name["x percent (%)"].get()) / 100.0
                sy = float(vars_by_name["y percent (%)"].get()) / 100.0
            self.push_vector_undo()
            self.transform_selected_points(lambda x, y: (ox + (x - ox) * sx, oy + (y - oy) * sy), selected_ids)
            self.show_scale_inspector()

        self.inspector_button("Apply Scale", apply_scale, True)

    def show_mirror_inspector(self) -> None:
        selected_ids = set(self.project.selected_vector_ids)
        bounds = self.selected_bounds(selected_ids)
        if bounds is None:
            return
        self.clear_inspector("Mirror")
        axis_var = self.inspector_field("axis", "x", ["x", "y"])
        anchor_var = self.inspector_field("anchor", "center", ANCHOR_CHOICES)

        def apply_mirror() -> None:
            current_bounds = self.selected_bounds(selected_ids)
            if current_bounds is None:
                return
            ox, oy = self.anchor_point(current_bounds, anchor_var.get())
            self.push_vector_undo()
            if axis_var.get() == "y":
                self.transform_selected_points(lambda x, y: (2 * ox - x, y), selected_ids)
            else:
                self.transform_selected_points(lambda x, y: (x, 2 * oy - y), selected_ids)
            self.show_mirror_inspector()

        self.inspector_button("Apply Mirror", apply_mirror, True)

    def show_rotate_inspector(self) -> None:
        selected_ids = set(self.project.selected_vector_ids)
        bounds = self.selected_bounds(selected_ids)
        if bounds is None:
            return
        self.clear_inspector("Rotate")
        angle_var = self.inspector_field("angle (deg)", "90.0")
        anchor_var = self.inspector_field("anchor", "center", ANCHOR_CHOICES)

        def apply_rotate() -> None:
            current_bounds = self.selected_bounds(selected_ids)
            if current_bounds is None:
                return
            angle = math.radians(float(angle_var.get()))
            ox, oy = self.anchor_point(current_bounds, anchor_var.get())
            cos_a, sin_a = math.cos(angle), math.sin(angle)
            self.push_vector_undo()
            self.transform_selected_points(
                lambda x, y: (ox + (x - ox) * cos_a - (y - oy) * sin_a, oy + (x - ox) * sin_a + (y - oy) * cos_a),
                selected_ids,
            )
            self.show_rotate_inspector()

        self.inspector_button("Apply Rotate", apply_rotate, True)

    def show_stock_inspector(self) -> None:
        units = self.project.units
        self.clear_inspector("Stock")
        width_var = self.inspector_field(f"width ({units_label(units)})", f"{from_mm(self.project.stock.width, units):.4f}")
        height_var = self.inspector_field(f"height ({units_label(units)})", f"{from_mm(self.project.stock.height, units):.4f}")
        thickness_var = self.inspector_field(f"thickness ({units_label(units)})", f"{from_mm(self.project.stock.thickness, units):.4f}")
        zero_var = self.inspector_field("zero", self.project.stock.zero, ANCHOR_CHOICES)
        safe_z_var = self.inspector_field(f"safe z ({units_label(units)})", f"{from_mm(self.project.stock.safe_z, units):.4f}")

        def apply_stock() -> None:
            self.project.stock.width = to_mm(float(width_var.get()), units)
            self.project.stock.height = to_mm(float(height_var.get()), units)
            self.project.stock.thickness = to_mm(float(thickness_var.get()), units)
            self.project.stock.zero = zero_var.get()
            self.project.stock.safe_z = to_mm(float(safe_z_var.get()), units)
            self.reset_view_states()
            self.refresh_all()
            self.show_stock_inspector()

        self.inspector_button("Apply Stock", apply_stock, True)

    def show_tiling_inspector(self) -> None:
        self.clear_inspector("Tiling")
        x_var = self.inspector_field("tiles x", self.project.tiles_x)
        y_var = self.inspector_field("tiles y", self.project.tiles_y)

        def apply_tiling() -> None:
            self.project.tiles_x = max(1, int(float(x_var.get())))
            self.project.tiles_y = max(1, int(float(y_var.get())))
            self.refresh_all()
            self.show_tiling_inspector()

        self.inspector_button("Apply Tiling", apply_tiling, True)

    def update_report(self) -> None:
        if not hasattr(self, "report"):
            return
        vectors = len(self.project.vectors)
        mesh = len(self.project.mesh.faces)
        heightmap = Path(self.project.heightmap_path).name if self.project.heightmap_path else "none"
        total_time = sum(path.estimate_minutes for path in self.current_paths)
        report = [
            f"Vectors: {vectors}",
            f"Mesh triangles: {mesh}",
            f"Heightmap: {heightmap}",
            f"Operations: {len(self.project.operations)}",
            f"Selected features: {len(self.project.selected_vector_ids)}",
            f"Generated paths: {len(self.current_paths)}",
            f"Estimated machining: {total_time:.1f} min",
            f"Display/export units: {units_label(self.project.units)}",
            "",
            "Modern CAM behaviors included:",
            "- Select vectors/features before creating an operation",
            "- Separate operations remember selected geometry",
            "- Tabs, stock setup, simulation playback, and separate exports",
            "- Separate operations and separate exports",
            "- Tool and machine profile libraries",
            "- Stock, safe-Z, pass depth, stepover, feeds",
            "- Vector profile, pocket, V-carve, inlay plug/female",
            "- Mesh and heightmap raster relief passes",
            "- Tile export for oversize jobs",
            "- GRBL-style post output",
        ]
        self.report.delete("1.0", END)
        self.report.insert("1.0", "\n".join(report))

    def import_dxf(self) -> None:
        path = filedialog.askopenfilename(filetypes=[("DXF files", "*.dxf"), ("All files", "*.*")])
        if not path:
            return
        try:
            self.project.vectors = parse_dxf(path)
            self.project.selected_vector_ids = {shape.id for shape in self.project.vectors}
            self.undo_stack.clear()
            self.redo_stack.clear()
            self.reset_view_states()
            self.project.file_path = path
            self.status_var.set(f"Imported {len(self.project.vectors)} DXF vector entities")
            self.workflow_step.set("2 Select")
        except Exception as exc:
            messagebox.showerror(APP_NAME, f"Could not import DXF:\n{exc}")
        self.refresh_all()

    def import_mesh(self) -> None:
        path = filedialog.askopenfilename(filetypes=[("3D files", "*.stl *.step *.stp"), ("STL files", "*.stl"), ("STEP files", "*.step *.stp"), ("All files", "*.*")])
        if not path:
            return
        if path.lower().endswith((".step", ".stp")):
            messagebox.showinfo(APP_NAME, "STEP import is planned for the full 3D kernel pass. STL import is available now.")
            self.status_var.set("STEP import is planned; STL import is available now.")
            return
        try:
            self.project.mesh = parse_stl(path)
            self.project.file_path = path
            self.reset_view_states()
            self.status_var.set(f"Imported STL mesh with {len(self.project.mesh.faces)} triangles")
            self.project.operations.append(Operation("3D Rough", "3D Rough", self.libraries.tools[0].name, depth=-6, stepdown=2))
            self.project.operations.append(Operation("3D Finish", "3D Finish", self.libraries.tools[2].name, depth=-6, stepover=12))
        except Exception as exc:
            messagebox.showerror(APP_NAME, f"Could not import mesh:\n{exc}")
        self.refresh_all()

    def import_heightmap(self) -> None:
        path = filedialog.askopenfilename(filetypes=[("Images", "*.png *.jpg *.jpeg *.bmp"), ("All files", "*.*")])
        if not path:
            return
        try:
            image = Image.open(path).convert("L")
            arr = np.asarray(image, dtype=float) / 255.0
            self.project.heightmap = arr
            self.project.heightmap_path = path
            self.reset_view_states()
            self.project.operations.append(Operation("Heightmap Relief", "Heightmap Relief", self.libraries.tools[2].name, depth=-8, stepover=12))
            self.status_var.set(f"Imported heightmap {image.width} px x {image.height} px")
        except Exception as exc:
            messagebox.showerror(APP_NAME, f"Could not import heightmap:\n{exc}")
        self.refresh_all()

    def edit_stock(self) -> None:
        units = self.project.units
        fields = {
            f"width ({units_label(units)})": from_mm(self.project.stock.width, units),
            f"height ({units_label(units)})": from_mm(self.project.stock.height, units),
            f"thickness ({units_label(units)})": from_mm(self.project.stock.thickness, units),
            "zero": self.project.stock.zero,
            f"safe_z ({units_label(units)})": from_mm(self.project.stock.safe_z, units),
        }
        dialog = EditorDialog(self.root, "Stock Setup", fields, {"zero": ANCHOR_CHOICES})
        self.root.wait_window(dialog)
        if dialog.result:
            self.project.stock.width = to_mm(float(dialog.result[f"width ({units_label(units)})"]), units)
            self.project.stock.height = to_mm(float(dialog.result[f"height ({units_label(units)})"]), units)
            self.project.stock.thickness = to_mm(float(dialog.result[f"thickness ({units_label(units)})"]), units)
            self.project.stock.zero = str(dialog.result["zero"])
            self.project.stock.safe_z = to_mm(float(dialog.result[f"safe_z ({units_label(units)})"]), units)
            self.reset_view_states()
            self.refresh_all()

    def edit_tiling(self) -> None:
        fields = {"tiles_x": self.project.tiles_x, "tiles_y": self.project.tiles_y}
        dialog = EditorDialog(self.root, "Tiling", fields)
        self.root.wait_window(dialog)
        if dialog.result:
            self.project.tiles_x = max(1, int(float(dialog.result["tiles_x"])))
            self.project.tiles_y = max(1, int(float(dialog.result["tiles_y"])))
            self.refresh_all()

    def open_tool_library(self) -> None:
        win = Toplevel(self.root)
        win.title("Tool Library")
        win.configure(bg="#111827")
        box = Listbox(win, bg="#020617", fg="#f9fafb", width=70)
        box.pack(fill=BOTH, expand=True, padx=12, pady=12)

        def refresh() -> None:
            box.delete(0, END)
            units = self.project.units
            for tool in self.libraries.tools:
                box.insert(
                    END,
                    f"{tool.name} | {tool.kind} | D {fmt_length(tool.diameter, units)} | "
                    f"F {fmt_feed(tool.feed, units)} | plunge {fmt_feed(tool.plunge, units)} | S {fmt_spindle(tool.spindle)}",
                )

        def add_tool() -> None:
            fields = self.tool_editor_fields(Tool(f"Tool {len(self.libraries.tools) + 1}"))
            dialog = EditorDialog(self.root, "Add Tool", fields)
            self.root.wait_window(dialog)
            if dialog.result:
                self.libraries.tools.append(self.tool_from_editor(dialog.result))
                self.libraries.save()
                refresh()

        def edit_tool() -> None:
            index = box.curselection()
            if not index:
                return
            tool = self.libraries.tools[index[0]]
            dialog = EditorDialog(self.root, "Edit Tool", self.tool_editor_fields(tool))
            self.root.wait_window(dialog)
            if dialog.result:
                self.libraries.tools[index[0]] = self.tool_from_editor(dialog.result)
                self.libraries.save()
                refresh()

        buttons = ttk.Frame(win, style="Panel.TFrame")
        buttons.pack(fill="x", padx=12, pady=(0, 12))
        ttk.Button(buttons, text="Add", command=add_tool).pack(side=LEFT, padx=3)
        ttk.Button(buttons, text="Edit", command=edit_tool).pack(side=LEFT, padx=3)
        refresh()

    def tool_editor_fields(self, tool: Tool) -> dict[str, object]:
        units = self.project.units
        return {
            "name": tool.name,
            "kind": tool.kind,
            f"diameter ({units_label(units)})": from_mm(tool.diameter, units),
            "angle (deg)": tool.angle,
            f"flute_length ({units_label(units)})": from_mm(tool.flute_length, units),
            f"pass_depth ({units_label(units)})": from_mm(tool.pass_depth, units),
            "stepover (%)": tool.stepover,
            f"feed ({feed_units_label(units)})": from_mm(tool.feed, units),
            f"plunge ({feed_units_label(units)})": from_mm(tool.plunge, units),
            "spindle (RPM)": tool.spindle,
        }

    def tool_from_editor(self, data: dict[str, object]) -> Tool:
        units = self.project.units
        return Tool(
            name=str(data["name"]),
            kind=str(data["kind"]),
            diameter=to_mm(float(data[f"diameter ({units_label(units)})"]), units),
            angle=float(data["angle (deg)"]),
            flute_length=to_mm(float(data[f"flute_length ({units_label(units)})"]), units),
            pass_depth=to_mm(float(data[f"pass_depth ({units_label(units)})"]), units),
            stepover=float(data["stepover (%)"]),
            feed=to_mm(float(data[f"feed ({feed_units_label(units)})"]), units),
            plunge=to_mm(float(data[f"plunge ({feed_units_label(units)})"]), units),
            spindle=int(float(data["spindle (RPM)"])),
        )

    def open_machine_library(self) -> None:
        win = Toplevel(self.root)
        win.title("Machine Profiles")
        win.configure(bg="#111827")
        box = Listbox(win, bg="#020617", fg="#f9fafb", width=80)
        box.pack(fill=BOTH, expand=True, padx=12, pady=12)

        def refresh() -> None:
            box.delete(0, END)
            units = self.project.units
            for machine in self.libraries.machines:
                box.insert(
                    END,
                    f"{machine.name} | X {fmt_length(machine.x_min, units)}-{fmt_length(machine.x_max, units)} | "
                    f"Y {fmt_length(machine.y_min, units)}-{fmt_length(machine.y_max, units)} | "
                    f"Z {fmt_length(machine.z_min, units)}-{fmt_length(machine.z_max, units)}",
                )

        def add_machine() -> None:
            fields = self.machine_editor_fields(Machine(f"Machine {len(self.libraries.machines) + 1}"))
            dialog = EditorDialog(self.root, "Add Machine", fields)
            self.root.wait_window(dialog)
            if dialog.result:
                self.libraries.machines.append(self.machine_from_editor(dialog.result))
                self.libraries.save()
                refresh()

        def edit_machine() -> None:
            index = box.curselection()
            if not index:
                return
            dialog = EditorDialog(self.root, "Edit Machine", self.machine_editor_fields(self.libraries.machines[index[0]]))
            self.root.wait_window(dialog)
            if dialog.result:
                self.libraries.machines[index[0]] = self.machine_from_editor(dialog.result)
                self.libraries.save()
                refresh()

        buttons = ttk.Frame(win, style="Panel.TFrame")
        buttons.pack(fill="x", padx=12, pady=(0, 12))
        ttk.Button(buttons, text="Add", command=add_machine).pack(side=LEFT, padx=3)
        ttk.Button(buttons, text="Edit", command=edit_machine).pack(side=LEFT, padx=3)
        refresh()

    def machine_editor_fields(self, machine: Machine) -> dict[str, object]:
        units = self.project.units
        return {
            "name": machine.name,
            f"x_min ({units_label(units)})": from_mm(machine.x_min, units),
            f"x_max ({units_label(units)})": from_mm(machine.x_max, units),
            f"y_min ({units_label(units)})": from_mm(machine.y_min, units),
            f"y_max ({units_label(units)})": from_mm(machine.y_max, units),
            f"z_min ({units_label(units)})": from_mm(machine.z_min, units),
            f"z_max ({units_label(units)})": from_mm(machine.z_max, units),
            f"rapid_feed ({feed_units_label(units)})": from_mm(machine.rapid_feed, units),
            "spindle_min (RPM)": machine.spindle_min,
            "spindle_max (RPM)": machine.spindle_max,
            "spindle_mode": machine.spindle_mode,
            "coolant": machine.coolant,
            "post": machine.post,
            "preamble": machine.preamble,
            "postamble": machine.postamble,
        }

    def machine_from_editor(self, data: dict[str, object]) -> Machine:
        units = self.project.units
        return Machine(
            name=str(data["name"]),
            x_min=to_mm(float(data[f"x_min ({units_label(units)})"]), units),
            x_max=to_mm(float(data[f"x_max ({units_label(units)})"]), units),
            y_min=to_mm(float(data[f"y_min ({units_label(units)})"]), units),
            y_max=to_mm(float(data[f"y_max ({units_label(units)})"]), units),
            z_min=to_mm(float(data[f"z_min ({units_label(units)})"]), units),
            z_max=to_mm(float(data[f"z_max ({units_label(units)})"]), units),
            rapid_feed=to_mm(float(data[f"rapid_feed ({feed_units_label(units)})"]), units),
            spindle_min=int(float(data["spindle_min (RPM)"])),
            spindle_max=int(float(data["spindle_max (RPM)"])),
            spindle_mode=str(data["spindle_mode"]),
            coolant=str(data["coolant"]).lower() in {"true", "1", "yes", "on"},
            post=str(data["post"]),
            preamble=str(data["preamble"]),
            postamble=str(data["postamble"]),
        )

    def add_operation(self) -> None:
        choices = ["Profile", "Pocket", "V-Carve", "V-Carve Inlay Female", "V-Carve Inlay Plug", "Heightmap Relief", "3D Rough", "3D Finish"]
        op_type = simpledialog.askstring(APP_NAME, "Operation type:\n" + "\n".join(choices), initialvalue=choices[0])
        if not op_type:
            return
        if op_type not in choices:
            messagebox.showwarning(APP_NAME, "Unknown operation type.")
            return
        tool_name = self.libraries.tools[2].name if "V-Carve" in op_type else self.libraries.tools[0].name
        if "3D" in op_type:
            tool_name = self.libraries.tools[3].name if "Finish" in op_type else self.libraries.tools[1].name
        vector_ids = sorted(self.project.selected_vector_ids)
        self.project.operations.append(Operation(op_type, op_type, tool_name, vector_ids=vector_ids))
        self.workflow_step.set("3 Toolpath")
        self.refresh_all()

    def selected_operation_index(self) -> int | None:
        selection = self.ops_list.curselection()
        return selection[0] if selection else None

    def edit_operation(self) -> None:
        index = self.selected_operation_index()
        if index is None:
            return
        operation = self.project.operations[index]
        self.project.selected_vector_ids = set(operation.vector_ids)
        units = self.project.units
        fields = {
            "name": operation.name,
            "op_type": operation.op_type,
            "tool": operation.tool,
            f"depth ({units_label(units)})": from_mm(operation.depth, units),
            f"stepdown ({units_label(units)})": from_mm(operation.stepdown, units),
            "stepover (%)": operation.stepover,
            f"allowance ({units_label(units)})": from_mm(operation.allowance, units),
            f"flat_depth ({units_label(units)})": from_mm(operation.flat_depth, units),
            "boundary": operation.boundary,
            "vector_ids": ",".join(str(item) for item in operation.vector_ids),
            "tabs_enabled": operation.tabs_enabled,
            f"tab_length ({units_label(units)})": from_mm(operation.tab_length, units),
            f"tab_thickness ({units_label(units)})": from_mm(operation.tab_thickness, units),
            "enabled": operation.enabled,
        }
        dialog = EditorDialog(self.root, "Edit Operation", fields)
        self.root.wait_window(dialog)
        if dialog.result:
            data = dialog.result
            self.project.operations[index] = Operation(
                name=str(data["name"]),
                op_type=str(data["op_type"]),
                tool=str(data["tool"]),
                depth=to_mm(float(data[f"depth ({units_label(units)})"]), units),
                stepdown=to_mm(float(data[f"stepdown ({units_label(units)})"]), units),
                stepover=float(data["stepover (%)"]),
                allowance=to_mm(float(data[f"allowance ({units_label(units)})"]), units),
                flat_depth=to_mm(float(data[f"flat_depth ({units_label(units)})"]), units),
                boundary=str(data["boundary"]),
                vector_ids=[int(item.strip()) for item in str(data.get("vector_ids", "")).split(",") if item.strip()],
                tabs_enabled=str(data["tabs_enabled"]).lower() in {"true", "1", "yes", "on"},
                tab_length=to_mm(float(data[f"tab_length ({units_label(units)})"]), units),
                tab_thickness=to_mm(float(data[f"tab_thickness ({units_label(units)})"]), units),
                enabled=str(data["enabled"]).lower() in {"true", "1", "yes", "on"},
            )
            self.refresh_all()

    def delete_operation(self) -> None:
        index = self.selected_operation_index()
        if index is not None:
            del self.project.operations[index]
            self.refresh_all()

    def generate_paths(self) -> None:
        self.current_paths = ToolpathEngine(self.project, self.libraries).generate_all()
        self.sim_index = 0
        self.sim_progress.set(0)
        self.workflow_step.set("4 Simulate")
        exporter = GCodeExporter(self.libraries.machines[0], self.project.stock, self.project.units)
        gcode = exporter.emit(self.current_paths)
        self.gcode_preview.delete("1.0", END)
        self.gcode_preview.insert("1.0", "\n".join(gcode.splitlines()[:80]))
        self.status_var.set(f"Generated {sum(len(p.moves) for p in self.current_paths)} moves across {len(self.current_paths)} operations")
        self.refresh_all()

    def clear_paths(self) -> None:
        self.current_paths = []
        self.gcode_preview.delete("1.0", END)
        self.refresh_all()

    def draw_preview(self) -> None:
        self.update_simbar_visibility()
        self.figure.clear()
        self.figure.subplots_adjust(left=0.04, right=0.99, bottom=0.06, top=0.99)
        is_2d = self.view_mode.get() == "2D Design"
        self.ax = self.figure.add_subplot(111) if is_2d else self.figure.add_subplot(111, projection="3d")
        self.ax.set_position([0.035, 0.055, 0.955, 0.925])
        self.ax.set_facecolor("#0f172a")
        self.ax.tick_params(colors="#94a3b8")
        axis_unit = units_label(self.project.units)
        self.ax.set_xlabel(f"X {axis_unit}", color="#cbd5e1")
        self.ax.set_ylabel(f"Y {axis_unit}", color="#cbd5e1")
        formatter = FuncFormatter(lambda value, _pos: self.format_axis_tick(value))
        self.ax.xaxis.set_major_formatter(formatter)
        self.ax.yaxis.set_major_formatter(formatter)
        if is_2d:
            self.draw_stock_2d()
        else:
            self.ax.set_zlabel(f"Z {axis_unit}", color="#cbd5e1")
            self.ax.zaxis.set_major_formatter(formatter)
            self.ax.set_proj_type("ortho")
            if hasattr(self.ax, "disable_mouse_rotation"):
                self.ax.disable_mouse_rotation()
            if self.view_mode.get() == "Simulation":
                self.ax.view_init(35, -45)
            else:
                self.ax.view_init(35, -45)
            self.draw_stock()
        for shape in self.project.vectors:
            if shape.points:
                xs, ys = zip(*shape.points)
                selected = shape.id in self.project.selected_vector_ids
                if is_2d:
                    self.ax.plot(xs, ys, color="#facc15" if selected else "#38bdf8", linewidth=2.4 if selected else 1.2)
                else:
                    zs = [0] * len(xs)
                    self.ax.plot(xs, ys, zs, color="#facc15" if selected else "#38bdf8", linewidth=2.4 if selected else 1.2)
        if len(self.project.mesh.vertices) and not is_2d:
            vertices = self.project.mesh.vertices
            self.ax.scatter(vertices[:: max(1, len(vertices) // 1200), 0], vertices[:: max(1, len(vertices) // 1200), 1], vertices[:: max(1, len(vertices) // 1200), 2], s=1, color="#a78bfa")
        if self.project.heightmap is not None and not is_2d:
            h = self.project.heightmap
            rows, cols = h.shape
            xs = np.linspace(0, self.project.stock.width, cols)
            ys = np.linspace(0, self.project.stock.height, rows)
            xx, yy = np.meshgrid(xs[:: max(1, cols // 60)], ys[:: max(1, rows // 60)])
            zz = -h[:: max(1, rows // 60), :: max(1, cols // 60)] * self.project.stock.thickness
            self.ax.plot_surface(xx, yy, zz, cmap="viridis", alpha=0.45, linewidth=0)
        if self.view_mode.get() == "Simulation" and self.current_paths:
            self.draw_simulation_stock()
        for path in self.current_paths:
            xs = [move[1] for move in path.moves if move[0] == "G1"]
            ys = [move[2] for move in path.moves if move[0] == "G1"]
            zs = [move[3] for move in path.moves if move[0] == "G1"]
            if xs:
                if is_2d:
                    self.ax.plot(xs, ys, linewidth=0.8, color="#f97316")
                else:
                    self.ax.plot(xs, ys, zs, linewidth=0.8, color="#f97316")
        if self.current_paths and self.sim_index > 0 and not is_2d:
            moves = self.all_moves()
            idx = min(self.sim_index, len(moves) - 1)
            _, x, y, z, _ = moves[idx]
            self.ax.scatter([x], [y], [z], color="#ef4444", s=40)
        if is_2d and self.mouse_action == "box_select" and self.mouse_start and self.mouse_last:
            x0, y0 = self.mouse_start
            x1, y1 = self.mouse_last
            self.ax.plot([x0, x1, x1, x0, x0], [y0, y0, y1, y1, y0], color="#93c5fd", linestyle="--", linewidth=1.1)
        self.apply_view_limits(is_2d)
        self.canvas.draw_idle()

    def apply_view_limits(self, is_2d: bool) -> None:
        mode = self.view_mode.get()
        state = self.view_states.get(mode)
        if state:
            self.ax.set_xlim(*state["xlim"])
            self.ax.set_ylim(*state["ylim"])
            if is_2d:
                self.ax.set_aspect("equal", adjustable="box")
                self.apply_2d_grid_ticks()
                self.ax.grid(True, color="#334155", linewidth=0.6)
            else:
                self.ax.set_zlim(*state["zlim"])
                self.ax.view_init(float(state["elev"]), float(state["azim"]))
            return
        if is_2d:
            self.ax.set_xlim(0, self.project.stock.width)
            self.ax.set_ylim(0, self.project.stock.height)
            self.ax.set_aspect("equal", adjustable="box")
            self.apply_2d_grid_ticks()
            self.ax.grid(True, color="#334155", linewidth=0.6)
            self.capture_view_state()
            return
        minx, miny, maxx, maxy = self.content_bounds()
        width = max(maxx - minx, 1.0)
        height = max(maxy - miny, 1.0)
        pad = max(width, height) * 0.06
        self.ax.set_xlim(minx - pad, maxx + pad)
        self.ax.set_ylim(miny - pad, maxy + pad)
        self.ax.set_zlim(-max(self.project.stock.thickness, 1), max(self.project.stock.safe_z, 1))
        self.capture_view_state()

    def capture_view_state(self) -> None:
        if not hasattr(self, "ax"):
            return
        mode = self.view_mode.get()
        state: dict[str, object] = {
            "xlim": tuple(self.ax.get_xlim()),
            "ylim": tuple(self.ax.get_ylim()),
        }
        if hasattr(self.ax, "get_zlim3d"):
            state["zlim"] = tuple(self.ax.get_zlim3d())
            state["elev"] = float(getattr(self.ax, "elev", 35))
            state["azim"] = float(getattr(self.ax, "azim", -45))
        self.view_states[mode] = state

    def reset_view_states(self) -> None:
        self.view_states.clear()

    def format_axis_tick(self, value_mm: float) -> str:
        value = from_mm(value_mm, self.project.units)
        if abs(value - round(value)) < 0.001:
            return str(int(round(value)))
        if abs(value * 2 - round(value * 2)) < 0.001:
            return f"{value:.1f}"
        return f"{value:.2f}"

    def apply_2d_grid_ticks(self) -> None:
        units = self.project.units
        width_u = from_mm(self.project.stock.width, units)
        height_u = from_mm(self.project.stock.height, units)
        step_u = nice_grid_step(max(width_u, height_u), 8)
        x_ticks_u = nice_ticks(0.0, width_u, step_u)
        y_ticks_u = nice_ticks(0.0, height_u, step_u)
        self.ax.xaxis.set_major_locator(FixedLocator([to_mm(value, units) for value in x_ticks_u]))
        self.ax.yaxis.set_major_locator(FixedLocator([to_mm(value, units) for value in y_ticks_u]))

    def update_simbar_visibility(self) -> None:
        if not hasattr(self, "simbar"):
            return
        if self.view_mode.get() == "Simulation":
            if not self.simbar.winfo_ismapped():
                self.simbar.pack(fill="x", pady=(8, 0))
        else:
            if self.simbar.winfo_ismapped():
                self.simbar.pack_forget()

    def content_bounds(self) -> tuple[float, float, float, float]:
        if self.project.vectors:
            minx, miny, maxx, maxy = bounds_from_vectors(self.project.vectors)
            return min(minx, 0.0), min(miny, 0.0), max(maxx, self.project.stock.width), max(maxy, self.project.stock.height)
        if len(self.project.mesh.vertices):
            mins = self.project.mesh.vertices[:, :2].min(axis=0)
            maxs = self.project.mesh.vertices[:, :2].max(axis=0)
            return float(mins[0]), float(mins[1]), float(maxs[0]), float(maxs[1])
        return 0.0, 0.0, self.project.stock.width, self.project.stock.height

    def all_moves(self) -> list[tuple[str, float, float, float, float]]:
        return [move for path in self.current_paths for move in path.moves]

    def draw_simulation_stock(self) -> None:
        moves = self.all_moves()
        if not moves:
            return
        step = max(min(self.project.stock.width, self.project.stock.height) / 70, 2.0)
        xs = np.arange(0, self.project.stock.width + step, step)
        ys = np.arange(0, self.project.stock.height + step, step)
        surface = np.zeros((len(ys), len(xs)))
        for mode, x, y, z, _feed in moves[: max(1, self.sim_index)]:
            if mode != "G1" or z >= 0:
                continue
            radius = 3.0
            cx = int(np.clip(round(x / step), 0, len(xs) - 1))
            cy = int(np.clip(round(y / step), 0, len(ys) - 1))
            cells = max(1, int(radius / step) + 1)
            for yy in range(max(0, cy - cells), min(len(ys), cy + cells + 1)):
                for xx in range(max(0, cx - cells), min(len(xs), cx + cells + 1)):
                    if math.hypot(xs[xx] - x, ys[yy] - y) <= radius + step:
                        surface[yy, xx] = min(surface[yy, xx], z)
        xx, yy = np.meshgrid(xs, ys)
        self.ax.plot_surface(xx, yy, surface, color="#8b5a2b", alpha=0.62, linewidth=0)

    def set_camera(self, elev: float, azim: float) -> None:
        if self.view_mode.get() == "2D Design":
            return
        self.ax.view_init(elev, azim)
        self.capture_view_state()
        self.canvas.draw_idle()

    def on_mouse_press(self, event) -> None:
        if event.inaxes != self.ax:
            return
        self.mouse_start = (event.xdata or 0.0, event.ydata or 0.0)
        self.mouse_last = self.mouse_start
        if event.button == 3:
            if self.view_mode.get() == "2D Design":
                return
            self.mouse_action = "rotate"
            self.mouse_last = (event.x, event.y)
        elif event.button == 2:
            self.mouse_action = "pan"
            self.pan_start_screen = (event.x, event.y)
            zlim = tuple(self.ax.get_zlim3d()) if hasattr(self.ax, "get_zlim3d") else None
            self.pan_start_limits = (tuple(self.ax.get_xlim()), tuple(self.ax.get_ylim()), zlim)
        elif event.button == 1:
            hit_id = self.nearest_vector_id(event.xdata, event.ydata)
            ctrl = self.event_has_modifier(event, "control")
            shift = self.event_has_modifier(event, "shift")
            if hit_id is None:
                if ctrl or shift:
                    self.mouse_action = "select_only"
                    return
                self.mouse_action = "box_select"
                self.drag_select_start = self.mouse_start
                self.drag_start_points = {}
            else:
                if shift:
                    self.toggle_vector_or_group(hit_id)
                    self.mouse_action = "select_only"
                    self.refresh_feature_list()
                    self.draw_preview()
                    return
                if ctrl:
                    self.toggle_vector_or_group(hit_id)
                    self.mouse_action = "select_only"
                    self.refresh_feature_list()
                    self.draw_preview()
                    return
                hit_shape = next((shape for shape in self.project.vectors if shape.id == hit_id), None)
                hit_group_ids = set()
                if hit_shape and hit_shape.group_id:
                    hit_group_ids = {shape.id for shape in self.project.vectors if shape.group_id == hit_shape.group_id}
                hit_is_selected = hit_id in self.project.selected_vector_ids or bool(hit_group_ids & self.project.selected_vector_ids)
                if not hit_is_selected:
                    self.select_vector_or_group(hit_id, additive=False)
                self.last_selected_vector_id = hit_id
                self.mouse_action = "select_move"
                self.pending_drag_snapshot = self.vector_history_snapshot()
                self.drag_start_points = {
                    shape.id: list(shape.points)
                    for shape in self.project.vectors
                    if shape.id in self.project.selected_vector_ids
                }
                self.refresh_feature_list()

    def on_mouse_release(self, event) -> None:
        box_selection: set[int] | None = None
        should_clear_box = self.mouse_action == "box_select"
        if self.mouse_action == "select_move" and self.mouse_start and self.mouse_last:
            dx = self.mouse_last[0] - self.mouse_start[0]
            dy = self.mouse_last[1] - self.mouse_start[1]
            if math.hypot(dx, dy) >= max(self.project.stock.width, self.project.stock.height) * 0.003:
                if self.pending_drag_snapshot is not None:
                    self.undo_stack.append(self.pending_drag_snapshot)
                    self.redo_stack.clear()
                    self.pending_drag_snapshot = None
                self.refresh_all()
            else:
                self.pending_drag_snapshot = None
                self.refresh_all()
        elif self.mouse_action == "box_select" and self.mouse_start and event.xdata is not None and event.ydata is not None:
            dx = event.xdata - self.mouse_start[0]
            dy = event.ydata - self.mouse_start[1]
            if math.hypot(dx, dy) < max(self.project.stock.width, self.project.stock.height) * 0.003:
                box_selection = set()
            else:
                box_selection = self.box_select_ids(self.mouse_start, (event.xdata, event.ydata))
        elif self.mouse_action == "pan":
            self.capture_view_state()
        self.mouse_action = ""
        self.mouse_start = None
        self.mouse_last = None
        self.drag_start_points = {}
        self.drag_select_start = None
        self.pending_drag_snapshot = None
        self.pan_start_screen = None
        self.pan_start_limits = None
        if box_selection is not None:
            self.apply_box_selection(box_selection)
        elif should_clear_box:
            self.draw_preview()

    def on_mouse_motion(self, event) -> None:
        if not self.mouse_action:
            return
        if self.mouse_action == "rotate":
            if event.x is None or event.y is None or self.mouse_last is None:
                return
            last_x, last_y = self.mouse_last
            dx = event.x - last_x
            dy = event.y - last_y
            self.ax.view_init(self.ax.elev - dy * 0.25, self.ax.azim + dx * 0.25)
            self.mouse_last = (event.x, event.y)
            self.capture_view_state()
            self.canvas.draw_idle()
            return
        if self.mouse_action == "pan" and self.pan_start_screen and self.pan_start_limits and event.x is not None and event.y is not None:
            start_x, start_y = self.pan_start_screen
            dx_px = event.x - start_x
            dy_px = event.y - start_y
            xlim, ylim, zlim = self.pan_start_limits
            bbox = self.ax.bbox
            width_px = max(float(bbox.width), 1.0)
            height_px = max(float(bbox.height), 1.0)
            dx_data = -dx_px / width_px * (xlim[1] - xlim[0])
            dy_data = -dy_px / height_px * (ylim[1] - ylim[0])
            self.ax.set_xlim(xlim[0] + dx_data, xlim[1] + dx_data)
            self.ax.set_ylim(ylim[0] + dy_data, ylim[1] + dy_data)
            if zlim is not None and hasattr(self.ax, "set_zlim3d"):
                self.ax.set_zlim3d(*zlim)
            self.capture_view_state()
            self.canvas.draw_idle()
            return
        if self.mouse_action == "select_move" and event.xdata is not None and event.ydata is not None and self.mouse_start:
            dx = event.xdata - self.mouse_start[0]
            dy = event.ydata - self.mouse_start[1]
            if not self.drag_start_points:
                return
            for shape in self.project.vectors:
                if shape.id in self.drag_start_points:
                    shape.points = [(x + dx, y + dy) for x, y in self.drag_start_points[shape.id]]
            self.mouse_last = (event.xdata, event.ydata)
            self.draw_preview()
        elif self.mouse_action == "box_select" and event.xdata is not None and event.ydata is not None:
            self.mouse_last = (event.xdata, event.ydata)
            self.draw_preview()

    def on_mouse_scroll(self, event) -> None:
        if event.inaxes != self.ax:
            return
        scale = 0.85 if event.button == "up" else 1.18
        xlim = self.ax.get_xlim()
        ylim = self.ax.get_ylim()
        cx = event.xdata if event.xdata is not None else sum(xlim) / 2
        cy = event.ydata if event.ydata is not None else sum(ylim) / 2
        self.ax.set_xlim(cx - (cx - xlim[0]) * scale, cx + (xlim[1] - cx) * scale)
        self.ax.set_ylim(cy - (cy - ylim[0]) * scale, cy + (ylim[1] - cy) * scale)
        if hasattr(self.ax, "get_zlim3d"):
            zlim = self.ax.get_zlim3d()
            cz = sum(zlim) / 2
            self.ax.set_zlim3d(cz - (cz - zlim[0]) * scale, cz + (zlim[1] - cz) * scale)
        self.capture_view_state()
        self.canvas.draw_idle()

    def nearest_vector_id(self, xdata: float | None, ydata: float | None) -> int | None:
        if xdata is None or ydata is None or not self.project.vectors:
            return None
        best_id = None
        best_distance = float("inf")
        for shape in self.project.vectors:
            for distance in self.shape_hit_distances(shape, xdata, ydata):
                if distance < best_distance:
                    best_distance = distance
                    best_id = shape.id
        if best_id is None or best_distance > self.current_hit_tolerance(4.0):
            return None
        return best_id

    def current_hit_tolerance(self, pixels: float = 8.0) -> float:
        if not hasattr(self, "ax"):
            return max(self.project.stock.width, self.project.stock.height) * 0.005
        xlim = self.ax.get_xlim()
        ylim = self.ax.get_ylim()
        bbox = self.ax.bbox
        data_per_px_x = abs(xlim[1] - xlim[0]) / max(float(bbox.width), 1.0)
        data_per_px_y = abs(ylim[1] - ylim[0]) / max(float(bbox.height), 1.0)
        return max(data_per_px_x, data_per_px_y) * pixels

    def event_has_modifier(self, event, modifier: str) -> bool:
        key = (event.key or "").lower()
        if modifier == "control" and ("control" in key or "ctrl" in key):
            return True
        if modifier == "shift" and "shift" in key:
            return True
        state = getattr(getattr(event, "guiEvent", None), "state", 0) or 0
        if modifier == "shift":
            return bool(state & 0x0001)
        if modifier == "control":
            return bool(state & 0x0004)
        return False

    def shape_hit_distances(self, shape: VectorShape, xdata: float, ydata: float) -> list[float]:
        points = shape.points
        if not points:
            return []
        distances = [math.hypot(x - xdata, y - ydata) for x, y in points]
        for idx in range(1, len(points)):
            distances.append(self.point_segment_distance(xdata, ydata, points[idx - 1], points[idx]))
        if shape.closed and len(points) > 2:
            distances.append(self.point_segment_distance(xdata, ydata, points[-1], points[0]))
        return distances

    def point_segment_distance(self, px: float, py: float, a: tuple[float, float], b: tuple[float, float]) -> float:
        ax, ay = a
        bx, by = b
        dx, dy = bx - ax, by - ay
        length_sq = dx * dx + dy * dy
        if length_sq == 0:
            return math.hypot(px - ax, py - ay)
        t = max(0.0, min(1.0, ((px - ax) * dx + (py - ay) * dy) / length_sq))
        return math.hypot(px - (ax + t * dx), py - (ay + t * dy))

    def select_vector_or_group(self, vector_id: int, additive: bool = False) -> None:
        shape = next((item for item in self.project.vectors if item.id == vector_id), None)
        if shape is None:
            return
        ids = {vector_id}
        if shape.group_id:
            ids = {item.id for item in self.project.vectors if item.group_id == shape.group_id}
        if additive:
            self.project.selected_vector_ids.update(ids)
        else:
            self.project.selected_vector_ids = ids
        self.last_selected_vector_id = vector_id
        self.workflow_step.set("2 Select")

    def toggle_vector_or_group(self, vector_id: int) -> None:
        shape = next((item for item in self.project.vectors if item.id == vector_id), None)
        if shape is None:
            return
        ids = {vector_id}
        if shape.group_id:
            ids = {item.id for item in self.project.vectors if item.group_id == shape.group_id}
        if ids <= self.project.selected_vector_ids:
            self.project.selected_vector_ids.difference_update(ids)
        else:
            self.project.selected_vector_ids.update(ids)
        self.last_selected_vector_id = vector_id
        self.workflow_step.set("2 Select")

    def shift_select_to_vector(self, vector_id: int) -> None:
        if not self.project.vectors:
            return
        id_order = [shape.id for shape in self.project.vectors]
        anchor = self.last_selected_vector_id
        if anchor not in id_order:
            anchor = min(self.project.selected_vector_ids, key=lambda item: id_order.index(item)) if self.project.selected_vector_ids else vector_id
        start = id_order.index(anchor)
        end = id_order.index(vector_id)
        lo, hi = sorted([start, end])
        self.project.selected_vector_ids.update(id_order[lo : hi + 1])
        self.last_selected_vector_id = vector_id
        self.workflow_step.set("2 Select")

    def box_select(self, start: tuple[float, float], end: tuple[float, float]) -> None:
        self.apply_box_selection(self.box_select_ids(start, end))

    def box_select_ids(self, start: tuple[float, float], end: tuple[float, float]) -> set[int]:
        minx, maxx = sorted([start[0], end[0]])
        miny, maxy = sorted([start[1], end[1]])
        selected = set()
        for shape in self.project.vectors:
            if not shape.points:
                continue
            if self.vector_box_coverage(shape, minx, miny, maxx, maxy) >= BOX_SELECT_MIN_COVERAGE:
                selected.add(shape.id)
        return selected

    def vector_box_coverage(self, shape: VectorShape, minx: float, miny: float, maxx: float, maxy: float) -> float:
        points = shape.points
        if not points:
            return 0.0
        segments = list(zip(points[:-1], points[1:]))
        if shape.closed and len(points) > 2:
            segments.append((points[-1], points[0]))
        if not segments:
            x, y = points[0]
            return 1.0 if minx <= x <= maxx and miny <= y <= maxy else 0.0

        inside_length = 0.0
        total_length = 0.0
        for (ax, ay), (bx, by) in segments:
            segment_length = math.hypot(bx - ax, by - ay)
            if segment_length <= 0:
                continue
            total_length += segment_length
            inside_length += self.clipped_segment_length(ax, ay, bx, by, minx, miny, maxx, maxy)
        if total_length <= 0:
            return 0.0
        return inside_length / total_length

    def clipped_segment_length(self, ax: float, ay: float, bx: float, by: float, minx: float, miny: float, maxx: float, maxy: float) -> float:
        dx = bx - ax
        dy = by - ay
        segment_length = math.hypot(dx, dy)
        if segment_length <= 0:
            return 0.0
        start_t = 0.0
        end_t = 1.0
        for edge, delta in ((ax - minx, -dx), (maxx - ax, dx), (ay - miny, -dy), (maxy - ay, dy)):
            if delta == 0:
                if edge < 0:
                    return 0.0
                continue
            t = edge / delta
            if delta < 0:
                if t > end_t:
                    return 0.0
                start_t = max(start_t, t)
            else:
                if t < start_t:
                    return 0.0
                end_t = min(end_t, t)
        return max(0.0, end_t - start_t) * segment_length

    def apply_box_selection(self, selected: set[int]) -> None:
        self.project.selected_vector_ids = selected
        if selected:
            id_order = [shape.id for shape in self.project.vectors]
            self.last_selected_vector_id = max(selected, key=lambda item: id_order.index(item))
        else:
            self.last_selected_vector_id = None
        self.workflow_step.set("2 Select")
        self.refresh_all()

    def select_nearest_at(self, event) -> None:
        best_id = self.nearest_vector_id(event.xdata, event.ydata)
        if best_id is None:
            self.clear_vector_selection()
            return
        if best_id in self.project.selected_vector_ids:
            self.project.selected_vector_ids.remove(best_id)
        else:
            self.select_vector_or_group(best_id, additive=True)
        self.workflow_step.set("2 Select")
        self.refresh_all()

    def on_sim_slider(self, value: str) -> None:
        moves = self.all_moves()
        if not moves:
            return
        self.sim_index = int(float(value) / 100.0 * (len(moves) - 1))
        self.draw_preview()

    def sim_rewind(self) -> None:
        self.sim_index = 0
        self.sim_progress.set(0)
        self.draw_preview()

    def sim_back(self) -> None:
        moves = self.all_moves()
        self.sim_index = max(0, self.sim_index - max(1, len(moves) // 50))
        self.sim_progress.set(100 * self.sim_index / max(len(moves) - 1, 1))
        self.draw_preview()

    def sim_forward(self) -> None:
        moves = self.all_moves()
        self.sim_index = min(max(len(moves) - 1, 0), self.sim_index + max(1, len(moves) // 50))
        self.sim_progress.set(100 * self.sim_index / max(len(moves) - 1, 1))
        self.draw_preview()

    def sim_end(self) -> None:
        moves = self.all_moves()
        self.sim_index = max(len(moves) - 1, 0)
        self.sim_progress.set(100)
        self.draw_preview()

    def sim_toggle(self) -> None:
        self.sim_playing = not self.sim_playing
        self.view_mode.set("Simulation")
        if self.sim_playing:
            self.sim_tick()

    def sim_tick(self) -> None:
        if not self.sim_playing:
            return
        moves = self.all_moves()
        if not moves or self.sim_index >= len(moves) - 1:
            self.sim_playing = False
            return
        self.sim_index = min(len(moves) - 1, self.sim_index + max(1, len(moves) // 120))
        self.sim_progress.set(100 * self.sim_index / max(len(moves) - 1, 1))
        self.draw_preview()
        self.root.after(120, self.sim_tick)

    def draw_stock(self) -> None:
        w, h, t = self.project.stock.width, self.project.stock.height, self.project.stock.thickness
        corners = [(0, 0, 0), (w, 0, 0), (w, h, 0), (0, h, 0), (0, 0, -t), (w, 0, -t), (w, h, -t), (0, h, -t)]
        edges = [(0, 1), (1, 2), (2, 3), (3, 0), (4, 5), (5, 6), (6, 7), (7, 4), (0, 4), (1, 5), (2, 6), (3, 7)]
        for a, b in edges:
            self.ax.plot([corners[a][0], corners[b][0]], [corners[a][1], corners[b][1]], [corners[a][2], corners[b][2]], color="#334155", linewidth=0.8)
        for tx in range(1, self.project.tiles_x):
            x = w * tx / self.project.tiles_x
            self.ax.plot([x, x], [0, h], [0, 0], color="#22c55e", linestyle="--", linewidth=0.8)
        for ty in range(1, self.project.tiles_y):
            y = h * ty / self.project.tiles_y
            self.ax.plot([0, w], [y, y], [0, 0], color="#22c55e", linestyle="--", linewidth=0.8)

    def draw_stock_2d(self) -> None:
        w, h = self.project.stock.width, self.project.stock.height
        self.ax.plot([0, w, w, 0, 0], [0, 0, h, h, 0], color="#64748b", linewidth=1.1)
        for tx in range(1, self.project.tiles_x):
            x = w * tx / self.project.tiles_x
            self.ax.plot([x, x], [0, h], color="#22c55e", linestyle="--", linewidth=0.8)
        for ty in range(1, self.project.tiles_y):
            y = h * ty / self.project.tiles_y
            self.ax.plot([0, w], [y, y], color="#22c55e", linestyle="--", linewidth=0.8)

    def ensure_paths(self) -> bool:
        if not self.current_paths:
            self.generate_paths()
        return bool(self.current_paths)

    def export_all(self) -> None:
        if not self.ensure_paths():
            messagebox.showwarning(APP_NAME, "No generated toolpaths to export.")
            return
        path = filedialog.asksaveasfilename(defaultextension=".nc", filetypes=[("G-code", "*.nc *.gcode"), ("All files", "*.*")])
        if not path:
            return
        exporter = GCodeExporter(self.libraries.machines[0], self.project.stock, self.project.units)
        Path(path).write_text(exporter.emit(self.current_paths), encoding="utf-8")
        self.status_var.set(f"Exported {path}")

    def export_separate(self) -> None:
        if not self.ensure_paths():
            messagebox.showwarning(APP_NAME, "No generated toolpaths to export.")
            return
        folder = filedialog.askdirectory()
        if not folder:
            return
        exporter = GCodeExporter(self.libraries.machines[0], self.project.stock, self.project.units)
        for idx, path in enumerate(self.current_paths, start=1):
            name = "".join(ch if ch.isalnum() or ch in "-_" else "_" for ch in path.operation.name)
            Path(folder, f"{idx:02d}_{name}.nc").write_text(exporter.emit([path]), encoding="utf-8")
        self.status_var.set(f"Exported {len(self.current_paths)} operation files")

    def export_tiles(self) -> None:
        if not self.ensure_paths():
            messagebox.showwarning(APP_NAME, "No generated toolpaths to export.")
            return
        folder = filedialog.askdirectory()
        if not folder:
            return
        exporter = GCodeExporter(self.libraries.machines[0], self.project.stock, self.project.units)
        for tx in range(self.project.tiles_x):
            for ty in range(self.project.tiles_y):
                gcode = exporter.emit(self.current_paths, (tx, ty), (self.project.tiles_x, self.project.tiles_y))
                Path(folder, f"tile_{tx + 1}_{ty + 1}.nc").write_text(gcode, encoding="utf-8")
        self.status_var.set(f"Exported {self.project.tiles_x * self.project.tiles_y} tile files")

    def run(self) -> None:
        self.root.mainloop()


def main() -> None:
    CamForgeApp().run()


if __name__ == "__main__":
    main()
