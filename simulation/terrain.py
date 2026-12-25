#!/usr/bin/env python3
"""Procedural terrain geometry definitions, 15-robot arena layout, and vectorized height queries."""

from __future__ import annotations

from dataclasses import dataclass
import numpy as np


@dataclass(frozen=True)
class TerrainBox:
    name: str
    cx: float
    cy: float
    cz: float
    hx: float
    hy: float
    hz: float
    pitch_deg: float = 0.0
    rgba: str = "0.45 0.55 0.68 1"
    solid: bool = True


@dataclass(frozen=True)
class ArenaRobotSpec:
    prefix: str
    x0: float
    y0: float
    coat: str
    label: str
    x_min: float
    x_max: float


ARENA_ROBOTS: list[ArenaRobotSpec] = [
    # Column A (X = -3.2 .. -0.35): Turning & Slalom agility robots
    ArenaRobotSpec("r0_",  -2.20, -1.80, "coat_cyan",    "R0  Cyan    [TURN LEFT]  ", -3.25, -0.35),
    ArenaRobotSpec("r1_",  -2.20, -0.90, "coat_magenta", "R1  Magenta [TURN RIGHT] ", -3.25, -0.35),
    ArenaRobotSpec("r2_",  -2.85,  0.00, "coat_red",     "R2  Red     [SLALOM L/R] ", -3.25, -0.30),
    ArenaRobotSpec("r3_",  -1.80, +0.90, "coat_teal",    "R3  Teal    [SPIN+STEP]  ", -3.25, -0.35),
    ArenaRobotSpec("r4_",  -2.50, +1.80, "coat_lime",    "R4  Lime    [PATROL L/R] ", -3.25, -0.35),
    # Column B (X = 0.0 .. +3.10): Primary Obstacle Parkour & Showcase
    ArenaRobotSpec("r5_",   0.00, -1.80, "coat_blue",    "R5  Blue    [STAIRS 1.6] ", -0.25,  3.00),
    ArenaRobotSpec("r6_",   0.00, -0.90, "coat_orange",  "R6  Orange  [UNEVEN 1.8] ", -0.25,  3.00),
    ArenaRobotSpec("r7_",   0.00,  0.00, "coat_green",   "R7  Green   [RAMP+PUSH]  ", -0.25,  3.00),
    ArenaRobotSpec("r8_",   0.00, +0.90, "coat_gold",    "R8  Gold    [TROT+BUMP]  ", -0.25,  3.00),
    ArenaRobotSpec("r9_",   0.25, +1.80, "coat_violet",  "R9  Violet  [SHOWCASE]   ", -0.25,  3.05),
    # Column C (X = +3.35 .. +6.50): Extended Higher Obstacles + Combined Turns
    ArenaRobotSpec("r10_",  3.40, -1.80, "coat_indigo",  "R10 Indigo  [STAIRS 1.8] ",  3.15,  6.35),
    ArenaRobotSpec("r11_",  3.40, -0.90, "coat_coral",   "R11 Coral   [ROUGH 1.9]  ",  3.15,  6.35),
    ArenaRobotSpec("r12_",  3.40,  0.00, "coat_emerald", "R12 Emerald [RAMP8.5+PSH]",  3.15,  6.35),
    ArenaRobotSpec("r13_",  3.40, +0.90, "coat_pink",    "R13 Pink    [TROT+SLALOM]",  3.15,  6.35),
    ArenaRobotSpec("r14_",  4.10, +1.80, "coat_ice",     "R14 Ice     [WALK4+TURN] ",  3.15,  6.35),
]


def make_flat_box(
    name: str, cx: float, cy: float, hx: float, hy: float, top_z: float, rgba: str, solid: bool = True
) -> TerrainBox:
    hz = 0.5 * top_z
    return TerrainBox(name=name, cx=cx, cy=cy, cz=hz, hx=hx, hy=hy, hz=hz, pitch_deg=0.0, rgba=rgba, solid=solid)


def make_ramp_from_start(
    name: str,
    start_x: float,
    cy: float,
    length_x: float,
    hy: float,
    pitch_deg: float,
    start_top_z: float,
    rgba: str,
    hz: float = 0.015,
) -> tuple[TerrainBox, float, float]:
    """Create a ramp box flush at (start_x, start_top_z) and return (box, end_x, end_top_z)."""
    rad = float(np.radians(pitch_deg))
    hx = 0.5 * length_x / max(1e-6, float(np.cos(rad)))
    cx = start_x + hx * float(np.cos(rad)) - hz * float(np.sin(rad))
    cz = start_top_z - hx * float(np.sin(rad)) - hz * float(np.cos(rad))
    end_x = cx + hx * float(np.cos(rad)) + hz * float(np.sin(rad))
    end_top_z = cz - hx * float(np.sin(rad)) + hz * float(np.cos(rad))
    return TerrainBox(name=name, cx=cx, cy=cy, cz=cz, hx=hx, hy=hy, hz=hz, pitch_deg=pitch_deg, rgba=rgba), end_x, end_top_z


def add_staircase(
    boxes: list[TerrainBox],
    prefix: str,
    start_x: float,
    cy: float,
    hy: float,
    step_h: float = 0.016,
    tread: float = 0.18,
    n_steps: int = 5,
    top_len: float = 0.36,
    rgba: str = "0.28 0.56 0.88 1",
) -> float:
    """Append symmetrical staircase (up -> plateau -> down) and return end X."""
    x = start_x
    hx = 0.5 * tread
    for i in range(n_steps):
        top_z = (i + 1) * step_h
        boxes.append(make_flat_box(f"{prefix}_u{i}", x + hx, cy, hx, hy, top_z, rgba))
        x += tread
    peak_z = n_steps * step_h
    boxes.append(make_flat_box(f"{prefix}_top", x + 0.5 * top_len, cy, 0.5 * top_len, hy, peak_z, rgba))
    x += top_len
    for i in range(n_steps - 1, 0, -1):
        top_z = i * step_h
        boxes.append(make_flat_box(f"{prefix}_d{i}", x + hx, cy, hx, hy, top_z, rgba))
        x += tread
    return x


def add_uneven_course(
    boxes: list[TerrainBox],
    prefix: str,
    start_x: float,
    cy: float,
    lane_hy: float,
    count: int = 12,
    spacing: float = 0.22,
    heights: tuple[float, ...] = (0.012, 0.017, 0.010, 0.016, 0.014, 0.018),
    rgba_a: str = "0.88 0.48 0.18 1",
    rgba_b: str = "0.72 0.38 0.16 1",
) -> float:
    """Append staggered uneven blocks & bars testing independent leg adaptation."""
    x = start_x
    sub_hy = min(0.18, 0.48 * lane_hy)
    for i in range(count):
        h = heights[i % len(heights)]
        mode = i % 3
        if mode == 0:
            boxes.append(make_flat_box(f"{prefix}_b{i}", x + 0.075, cy + 0.46 * lane_hy, 0.075, sub_hy, h, rgba_a))
        elif mode == 1:
            boxes.append(make_flat_box(f"{prefix}_b{i}", x + 0.075, cy - 0.46 * lane_hy, 0.075, sub_hy, h, rgba_b))
        else:
            bar_h = min(0.016, h)
            boxes.append(make_flat_box(f"{prefix}_b{i}", x + 0.06, cy, 0.055, lane_hy, bar_h, rgba_a))
        x += spacing
    return x


def add_ramp_course(
    boxes: list[TerrainBox],
    prefix: str,
    start_x: float,
    cy: float,
    hy: float,
    angle_deg: float = 7.5,
    length_x: float = 0.56,
    top_len: float = 0.38,
    rgba: str = "0.24 0.72 0.46 1",
) -> float:
    """Append uphill ramp -> plateau -> downhill ramp back to z=0."""
    b_up, x_top, z_top = make_ramp_from_start(
        f"{prefix}_up", start_x, cy, length_x, hy, pitch_deg=-abs(angle_deg), start_top_z=0.0, rgba=rgba
    )
    boxes.append(b_up)
    boxes.append(make_flat_box(f"{prefix}_plat", x_top + 0.5 * top_len, cy, 0.5 * top_len, hy, z_top, rgba))
    b_dn, x_end, _ = make_ramp_from_start(
        f"{prefix}_dn", x_top + top_len, cy, length_x, hy, pitch_deg=+abs(angle_deg), start_top_z=z_top, rgba=rgba
    )
    boxes.append(b_dn)
    return x_end


def training_terrain_boxes() -> list[TerrainBox]:
    """Compact 24-box obstacle terrain layout for fast GPU Warp RL (Y=0 stays open flat)."""
    boxes: list[TerrainBox] = []
    add_staircase(boxes, "tr_st", start_x=0.45, cy=3.5, hy=0.75, step_h=0.016, tread=0.18, n_steps=5, top_len=0.36)
    add_uneven_course(boxes, "tr_un", start_x=0.42, cy=-3.5, lane_hy=0.34, count=10, spacing=0.22)
    add_ramp_course(boxes, "tr_rm", start_x=0.42, cy=7.0, hy=0.75, angle_deg=7.5, length_x=0.56, top_len=0.36)
    return boxes


def arena_terrain_boxes() -> list[TerrainBox]:
    """15-robot 3-column x 5-row parkour & turning arena."""
    boxes: list[TerrainBox] = []
    # Column A Slalom markers (visual cones/posts at R2 Y=0.00 so robot weaves Left/Right)
    for si, (sx, sy) in enumerate(((-2.25, +0.16), (-1.65, -0.16), (-1.05, +0.16))):
        boxes.append(make_flat_box(f"a_cone_{si}", sx, sy, 0.025, 0.025, 0.09, "0.98 0.42 0.14 1", solid=False))

    # Column B (X = 0.0 .. 3.0): Main 5 obstacle lanes
    add_staircase(boxes, "b_st", start_x=0.45, cy=-1.80, hy=0.34, step_h=0.016, tread=0.18, n_steps=5, top_len=0.36, rgba="0.24 0.56 0.92 1")
    add_uneven_course(boxes, "b_un", start_x=0.42, cy=-0.90, lane_hy=0.32, count=10, spacing=0.22, rgba_a="0.92 0.48 0.16 1", rgba_b="0.74 0.35 0.12 1")
    add_ramp_course(boxes, "b_rm", start_x=0.45, cy=0.00, hy=0.34, angle_deg=7.5, length_x=0.56, top_len=0.36, rgba="0.22 0.76 0.46 1")
    for i in range(6):
        bh = 0.010 + (i % 3) * 0.0015
        boxes.append(make_flat_box(f"b_hb{i}", 0.55 + i * 0.38, +0.90, 0.045, 0.32, bh, "0.90 0.72 0.18 1"))

    # Column C (X = +3.4 .. +6.35): Extended higher obstacles + combined turns
    add_staircase(boxes, "c_st", start_x=3.80, cy=-1.80, hy=0.34, step_h=0.018, tread=0.19, n_steps=4, top_len=0.32, rgba="0.34 0.38 0.88 1")
    add_uneven_course(
        boxes, "c_un", start_x=3.80, cy=-0.90, lane_hy=0.32, count=10, spacing=0.21,
        heights=(0.014, 0.018, 0.012, 0.019, 0.015, 0.017),
        rgba_a="0.95 0.42 0.36 1", rgba_b="0.78 0.28 0.24 1",
    )
    add_ramp_course(boxes, "c_rm", start_x=3.82, cy=0.00, hy=0.34, angle_deg=8.5, length_x=0.56, top_len=0.36, rgba="0.16 0.68 0.58 1")
    for i in range(5):
        cy_off = 0.14 if i % 2 == 0 else -0.14
        boxes.append(make_flat_box(f"c_sl_{i}", 3.90 + i * 0.42, +0.90 + cy_off, 0.045, 0.18, 0.012, "0.92 0.44 0.70 1"))
    return boxes


class TerrainHeightMap:
    """Fast vectorized ground height lookup over solid box/ramp primitives."""

    def __init__(self, boxes: list[TerrainBox]):
        solid_boxes = [b for b in boxes if b.solid]
        self.boxes = solid_boxes
        n = len(solid_boxes)
        if n == 0:
            self.empty = True
            return
        self.empty = False
        self.cx = np.array([b.cx for b in solid_boxes], dtype=np.float32)
        self.cy = np.array([b.cy for b in solid_boxes], dtype=np.float32)
        self.hx = np.array([b.hx for b in solid_boxes], dtype=np.float32)
        self.hy = np.array([b.hy for b in solid_boxes], dtype=np.float32)
        self.cz = np.array([b.cz for b in solid_boxes], dtype=np.float32)
        self.hz = np.array([b.hz for b in solid_boxes], dtype=np.float32)
        rad = np.radians(np.array([b.pitch_deg for b in solid_boxes], dtype=np.float32))
        self.sin_p = np.sin(rad).astype(np.float32)
        self.cos_p = np.cos(rad).astype(np.float32)

    def height_at(self, xy: np.ndarray) -> np.ndarray:
        """Compute exact terrain top surface Z (>= 0) for xy shape (..., 2)."""
        if self.empty:
            return np.zeros(xy.shape[:-1], dtype=np.float32)
        pts = xy.reshape(-1, 2)
        dx = pts[:, 0:1] - self.cx[None, :]
        dy = pts[:, 1:2] - self.cy[None, :]
        lx = (dx - self.hz[None, :] * self.sin_p[None, :]) / np.maximum(1e-5, self.cos_p[None, :])
        inside = (np.abs(lx) <= (self.hx[None, :] + 0.015)) & (np.abs(dy) <= (self.hy[None, :] + 0.015))
        surf_z = self.cz[None, :] - lx * self.sin_p[None, :] + self.hz[None, :] * self.cos_p[None, :]
        h = np.where(inside, np.maximum(0.0, surf_z), 0.0)
        return np.max(h, axis=1).reshape(xy.shape[:-1]).astype(np.float32)
