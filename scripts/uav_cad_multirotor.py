#!/usr/bin/env python3
"""
Production-Grade Parametric Multirotor 3D CAD Engine (4 / 6 / 8 Motors, X / Deadcat)
Outputs:
  - CNC-cuttable structural plates & arms (.stl, .step, .dxf)
  - 3D-printed PETG/TPU functional bays & mounts (.stl, .step)
  - Full assembly including reference hardware solids (ASSEMBLY.step, ASSEMBLY.stl)
  - True trimesh watertightness audit + exact clearance/collision audit
  - Real gmsh 3D tetrahedral mesh on arm_0 (arm_0.msh)
  - High-DPI engineering renders (4view.png, internal_stack_cutaway.png)
  - Turkish manufacturing/assembly guide (BASKI_VE_MONTAJ_REHBERI.md)
  - Machine-readable report (cad_report.json)

Coordinate convention:
  +X = Forward (FPV/EO camera faces +X)
  +Y = Left (Port)
  +Z = Up (Motors & props above arms; landing skids downward -Z)
  Z = 0.0 is the bottom face of bottom_plate.
"""
from __future__ import annotations

import argparse
import copy
import json
import math
import os
import re
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

# Material densities in g/mm^3
DENSITY = {
    "CF_3K": 1.50e-3,
    "PETG": 1.27e-3,
    "TPU": 1.21e-3,
    "AL_6061": 2.70e-3,
    "CU_PCB": 1.85e-3,
    "LIPO": 1.90e-3,
    "MOTOR": 4.20e-3,
    "PAYLOAD": 1.15e-3,
}

GATE_PROP_TO_PROP_MM = 20.0
GATE_PROP_TO_PLATE_MM = 12.0
GATE_BELLY_GROUND_MM = 20.0


# ---------------------------------------------------------------------------
# 2D Geometry Helpers (single source of truth for build123d, DXF, clearances)
# ---------------------------------------------------------------------------

def signed_area(pts: list[tuple[float, float]]) -> float:
    n = len(pts)
    if n < 3:
        return 0.0
    s = 0.0
    for i in range(n):
        x1, y1 = pts[i]
        x2, y2 = pts[(i + 1) % n]
        s += x1 * y2 - x2 * y1
    return 0.5 * s


def ensure_ccw(pts: list[tuple[float, float]]) -> list[tuple[float, float]]:
    # Deduplicate consecutive nearly-identical vertices
    cleaned: list[tuple[float, float]] = []
    for p in pts:
        if not cleaned or math.hypot(p[0] - cleaned[-1][0], p[1] - cleaned[-1][1]) > 1e-4:
            cleaned.append((float(p[0]), float(p[1])))
    if len(cleaned) > 1 and math.hypot(cleaned[0][0] - cleaned[-1][0], cleaned[0][1] - cleaned[-1][1]) <= 1e-4:
        cleaned.pop()
    if signed_area(cleaned) < 0:
        cleaned.reverse()
    return cleaned


def fillet_polygon(
    pts: list[tuple[float, float]],
    radius: float | list[float],
    arc_segs: int = 7,
) -> list[tuple[float, float]]:
    """Round polygon corners safely using circular tangent arcs (pure Python)."""
    poly = ensure_ccw(pts)
    n = len(poly)
    if n < 3:
        return poly
    radii = [radius] * n if isinstance(radius, (int, float)) else list(radius)
    out: list[tuple[float, float]] = []
    for i in range(n):
        p_prev = np.array(poly[(i - 1) % n], dtype=float)
        p_curr = np.array(poly[i], dtype=float)
        p_next = np.array(poly[(i + 1) % n], dtype=float)
        v1 = p_prev - p_curr
        v2 = p_next - p_curr
        l1 = float(np.linalg.norm(v1))
        l2 = float(np.linalg.norm(v2))
        r = max(0.0, float(radii[i]))
        if l1 < 1e-4 or l2 < 1e-4 or r < 0.05:
            out.append((float(p_curr[0]), float(p_curr[1])))
            continue
        u1 = v1 / l1
        u2 = v2 / l2
        dot = float(np.clip(np.dot(u1, u2), -0.9999, 0.9999))
        theta = math.acos(dot)
        if theta > math.radians(176.0) or theta < math.radians(6.0):
            out.append((float(p_curr[0]), float(p_curr[1])))
            continue
        tan_half = math.tan(theta / 2.0)
        dist = r / tan_half
        max_d = 0.42 * min(l1, l2)
        if dist > max_d:
            dist = max_d
            r = dist * tan_half
        if r < 0.05:
            out.append((float(p_curr[0]), float(p_curr[1])))
            continue
        t1 = p_curr + u1 * dist
        t2 = p_curr + u2 * dist
        bis = u1 + u2
        bis_len = float(np.linalg.norm(bis))
        if bis_len < 1e-5:
            out.append((float(p_curr[0]), float(p_curr[1])))
            continue
        bis_u = bis / bis_len
        center = p_curr + bis_u * (r / math.sin(theta / 2.0))
        a1 = math.atan2(t1[1] - center[1], t1[0] - center[0])
        a2 = math.atan2(t2[1] - center[1], t2[0] - center[0])
        da = a2 - a1
        while da <= -math.pi:
            da += 2.0 * math.pi
        while da > math.pi:
            da -= 2.0 * math.pi
        for s in range(arc_segs + 1):
            ang = a1 + da * (s / arc_segs)
            out.append((float(center[0] + r * math.cos(ang)), float(center[1] + r * math.sin(ang))))
    return ensure_ccw(out)


def rounded_rect_pts(cx: float, cy: float, w: float, h: float, r: float, segs: int = 6) -> list[tuple[float, float]]:
    r = min(r, 0.46 * min(w, h))
    hw, hh = w / 2.0, h / 2.0
    if r < 0.05:
        return [(cx - hw, cy - hh), (cx + hw, cy - hh), (cx + hw, cy + hh), (cx - hw, cy + hh)]
    corners = [
        (cx + hw - r, cy - hh + r, -math.pi / 2.0, 0.0),
        (cx + hw - r, cy + hh - r, 0.0, math.pi / 2.0),
        (cx - hw + r, cy + hh - r, math.pi / 2.0, math.pi),
        (cx - hw + r, cy - hh + r, math.pi, 1.5 * math.pi),
    ]
    pts: list[tuple[float, float]] = []
    for ox, oy, a0, a1 in corners:
        for s in range(segs + 1):
            a = a0 + (a1 - a0) * (s / segs)
            pts.append((ox + r * math.cos(a), oy + r * math.sin(a)))
    return ensure_ccw(pts)


def slot_pts(cx: float, cy: float, length: float, width: float, angle_deg: float = 0.0, segs: int = 8) -> list[tuple[float, float]]:
    """Stadium slot centered at (cx, cy) with overall length >= width."""
    if length < width:
        length, width = width, length
        angle_deg += 90.0
    r = width / 2.0
    hl = max(0.0, (length - width) / 2.0)
    ca = math.cos(math.radians(angle_deg))
    sa = math.sin(math.radians(angle_deg))
    pts: list[tuple[float, float]] = []
    # Right semicircle
    for s in range(segs + 1):
        a = -math.pi / 2.0 + math.pi * (s / segs)
        lx, ly = hl + r * math.cos(a), r * math.sin(a)
        pts.append((cx + lx * ca - ly * sa, cy + lx * sa + ly * ca))
    # Left semicircle
    for s in range(segs + 1):
        a = math.pi / 2.0 + math.pi * (s / segs)
        lx, ly = -hl + r * math.cos(a), r * math.sin(a)
        pts.append((cx + lx * ca - ly * sa, cy + lx * sa + ly * ca))
    return ensure_ccw(pts)


def arc_slot_pts(
    pivot_x: float,
    pivot_y: float,
    radius: float,
    width: float,
    a_start_deg: float,
    a_end_deg: float,
    segs: int = 12,
) -> list[tuple[float, float]]:
    """Curved tilt slot centered on (pivot_x, pivot_y)."""
    hw = width / 2.0
    r_out = radius + hw
    r_in = max(0.5, radius - hw)
    a0, a1 = math.radians(a_start_deg), math.radians(a_end_deg)
    pts: list[tuple[float, float]] = []
    # Outer arc
    for s in range(segs + 1):
        a = a0 + (a1 - a0) * (s / segs)
        pts.append((pivot_x + r_out * math.cos(a), pivot_y + r_out * math.sin(a)))
    # End cap at a1
    c1x, c1y = pivot_x + radius * math.cos(a1), pivot_y + radius * math.sin(a1)
    for s in range(1, 7):
        ang = a1 + math.pi * (s / 6.0)
        pts.append((c1x + hw * math.cos(ang), c1y + hw * math.sin(ang)))
    # Inner arc reverse
    for s in range(segs, -1, -1):
        a = a0 + (a1 - a0) * (s / segs)
        pts.append((pivot_x + r_in * math.cos(a), pivot_y + r_in * math.sin(a)))
    # Start cap at a0
    c0x, c0y = pivot_x + radius * math.cos(a0), pivot_y + radius * math.sin(a0)
    for s in range(1, 7):
        ang = a0 + math.pi + math.pi * (s / 6.0)
        pts.append((c0x + hw * math.cos(ang), c0y + hw * math.sin(ang)))
    return ensure_ccw(pts)


def point_in_poly(x: float, y: float, poly: list[tuple[float, float]]) -> bool:
    inside = False
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        if ((y1 > y) != (y2 > y)) and (x < (x2 - x1) * (y - y1) / (y2 - y1 + 1e-18) + x1):
            inside = not inside
    return inside


def dist_point_to_segment(px: float, py: float, x1: float, y1: float, x2: float, y2: float) -> float:
    dx, dy = x2 - x1, y2 - y1
    l2 = dx * dx + dy * dy
    if l2 < 1e-12:
        return math.hypot(px - x1, py - y1)
    t = max(0.0, min(1.0, ((px - x1) * dx + (py - y1) * dy) / l2))
    return math.hypot(px - (x1 + t * dx), py - (y1 + t * dy))


def dist_point_to_poly_boundary(px: float, py: float, poly: list[tuple[float, float]]) -> float:
    best = 1e9
    n = len(poly)
    for i in range(n):
        x1, y1 = poly[i]
        x2, y2 = poly[(i + 1) % n]
        d = dist_point_to_segment(px, py, x1, y1, x2, y2)
        if d < best:
            best = d
    return best


def signed_dist_point_to_poly(px: float, py: float, poly: list[tuple[float, float]]) -> float:
    """Positive outside polygon, negative inside."""
    d = dist_point_to_poly_boundary(px, py, poly)
    return -d if point_in_poly(px, py, poly) else d


def poly_bbox(poly: list[tuple[float, float]]) -> tuple[float, float, float, float]:
    xs = [p[0] for p in poly]
    ys = [p[1] for p in poly]
    return min(xs), max(xs), min(ys), max(ys)


def cutout_is_safe(
    cut_poly: list[tuple[float, float]],
    outer_poly: list[tuple[float, float]],
    holes: list[tuple[float, float, float]],
    existing_cuts: list[list[tuple[float, float]]],
    wall_margin: float = 3.2,
    hole_margin: float = 2.6,
    cut_margin: float = 2.8,
) -> bool:
    """Verify a lightening cutout stays safely inside outer boundary and clear of all holes/slots."""
    if len(cut_poly) < 3 or abs(signed_area(cut_poly)) < 4.0:
        return False
    # Check vertices of cutout
    for x, y in cut_poly:
        if not point_in_poly(x, y, outer_poly):
            return False
        if dist_point_to_poly_boundary(x, y, outer_poly) < wall_margin:
            return False
        for hx, hy, hr in holes:
            if math.hypot(x - hx, y - hy) < hr + hole_margin:
                return False
    # Check hole centers against cutout boundary/interior
    for hx, hy, hr in holes:
        if point_in_poly(hx, hy, cut_poly):
            return False
        if dist_point_to_poly_boundary(hx, hy, cut_poly) < hr + hole_margin:
            return False
    # Check clearance against existing cutouts/slots
    for ex in existing_cuts:
        ex_minx, ex_maxx, ex_miny, ex_maxy = poly_bbox(ex)
        c_minx, c_maxx, c_miny, c_maxy = poly_bbox(cut_poly)
        if (c_maxx + cut_margin < ex_minx or c_minx - cut_margin > ex_maxx or
                c_maxy + cut_margin < ex_miny or c_miny - cut_margin > ex_maxy):
            continue
        for x, y in cut_poly:
            if point_in_poly(x, y, ex):
                return False
            if dist_point_to_poly_boundary(x, y, ex) < cut_margin:
                return False
        for x, y in ex:
            if point_in_poly(x, y, cut_poly):
                return False
            if dist_point_to_poly_boundary(x, y, cut_poly) < cut_margin:
                return False
    return True


def parse_dims_str(val: str, expected_n: int) -> tuple[float, ...]:
    nums = [float(x) for x in re.findall(r"[0-9]+(?:\.[0-9]+)?", str(val))]
    if len(nums) != expected_n:
        raise ValueError(f"Expected {expected_n} numbers in '{val}', got {nums}")
    return tuple(nums)


# ---------------------------------------------------------------------------
# Spec Data Container
# ---------------------------------------------------------------------------

@dataclass
class Plate2DSpec:
    name: str
    outer: list[tuple[float, float]]
    cutouts: list[list[tuple[float, float]]] = field(default_factory=list)
    holes: list[tuple[float, float, float]] = field(default_factory=list)  # (cx, cy, r)
    motor_holes: list[tuple[float, float, float]] = field(default_factory=list)
    slots: list[list[tuple[float, float]]] = field(default_factory=list)
    thickness: float = 2.5
    material: str = "CF_3K"
    qty: int = 1
    labels: list[tuple[float, float, str]] = field(default_factory=list)

    def all_sub_polys(self) -> list[list[tuple[float, float]]]:
        return self.cutouts + self.slots

    def all_holes(self) -> list[tuple[float, float, float]]:
        return self.holes + self.motor_holes


@dataclass
class FrameParams:
    name: str
    mass_kg: float
    n_motors: int
    prop_in: float
    prop_mm: float
    layout: str
    motor_mount_mm: str
    mount_x_mm: float
    mount_y_mm: float
    battery_mm: tuple[float, float, float]  # (L, W, H)
    battery_mount: str  # bottom | top
    payload_g: float
    payload_mm: tuple[float, float, float]  # (L, W, H) or (0,0,0)
    plate_thick_mm: float
    mid_thick_mm: float
    top_thick_mm: float
    arm_thick_mm: float
    standoff_h_mm: float
    # Layout dimensions
    wheelbase_mm: float
    arm_angles_deg: list[float]
    arm_anchors_xy: list[tuple[float, float]]  # root bolt datum in XY
    motor_positions_xy: list[tuple[float, float]]
    arm_length_mm: float  # root datum (anchor) -> motor center
    arm_root_width_mm: float
    arm_mid_width_mm: float
    arm_tip_r_mm: float
    include_25x25: bool
    # Body dimensions
    x_front_mm: float
    x_rear_mm: float  # positive distance toward -X
    body_half_w_mm: float
    hub_radius_mm: float
    # Camera bay
    cam_x_mm: float
    cam_z_mm: float
    cam_inner_w_mm: float
    # Stack & VTX & GPS
    stack_x_mm: float
    vtx_x_mm: float
    gps_x_mm: float
    gps_mast_h_mm: float
    # Skids
    skid_y_mm: float
    skid_foot_d_mm: float
    z_ground_mm: float
    # Motor visual/clearance dims
    motor_od_mm: float
    motor_h_mm: float
    prop_z_mm: float
    # Derived Z planes
    z_bot_top: float
    z_arm_bot: float
    z_arm_top: float
    z_mid_bot: float
    z_mid_top: float
    z_top_bot: float
    z_top_top: float
    # Standoff coordinates
    standoff_xy: list[tuple[float, float]]
    # Exact body plate polygon (used for clearance solver)
    bottom_outer_pts: list[tuple[float, float]] = field(default_factory=list)
    top_outer_pts: list[tuple[float, float]] = field(default_factory=list)
    mid_outer_pts: list[tuple[float, float]] = field(default_factory=list)
    battery_center_xyz: tuple[float, float, float] = (0.0, 0.0, 0.0)
    payload_center_xyz: tuple[float, float, float] = (0.0, 0.0, 0.0)
    xt_type: str = "XT60"
    cells: int = 6
    warnings: list[str] = field(default_factory=list)


# ---------------------------------------------------------------------------
# Parametric Sizing & Clearance Solver
# ---------------------------------------------------------------------------

def _make_body_outer_quad(
    x_front: float,
    x_rear: float,
    body_half_w: float,
    w_nose: float,
    w_tail: float,
    arm_anchors: list[tuple[float, float]],
    arm_angles: list[float],
    kind: str,
) -> list[tuple[float, float]]:
    """Sculpted waisted multirotor plate outline (front visor on top_plate)."""
    x_visor = x_front + (12.0 if kind == "top" else 0.0)
    w_n = w_nose + (2.0 if kind == "top" else 0.0)
    x_shoulder_f = min(x_front - 20.0, max(22.0, arm_anchors[0][0] + 18.0))
    x_shoulder_r = max(-x_rear + 20.0, min(-22.0, arm_anchors[-1][0] - 18.0))
    lobe_f_w = body_half_w + (6.0 if kind in ("bottom", "mid") else 1.5)
    lobe_r_w = body_half_w + (6.0 if kind in ("bottom", "mid") else 1.5)
    waist_w = body_half_w - (3.5 if kind in ("bottom", "mid") else 5.0)
    if kind == "mid":
        # Mid clamp plate covers arm roots & core stack/VTX/cam mount, stops flush at front camera ear
        x_visor = x_front - 1.5
        w_n = w_nose - 0.5
        x_tail = -x_rear + 1.5
    else:
        x_tail = -x_rear

    pts = [
        (x_visor, -w_n * 0.78),
        (x_front - 10.0, -w_n),
        (x_shoulder_f, -lobe_f_w),
        (16.0, -waist_w),
        (-16.0, -waist_w),
        (x_shoulder_r, -lobe_r_w),
        (x_tail + 12.0, -w_tail),
        (x_tail, -w_tail * 0.78),
        (x_tail, w_tail * 0.78),
        (x_tail + 12.0, w_tail),
        (x_shoulder_r, lobe_r_w),
        (-16.0, waist_w),
        (16.0, waist_w),
        (x_shoulder_f, lobe_f_w),
        (x_front - 10.0, w_n),
        (x_visor, w_n * 0.78),
    ]
    return fillet_polygon(pts, radius=7.5, arc_segs=6)


def _make_body_outer_hub(
    hub_r: float,
    x_front: float,
    x_rear: float,
    w_nose: float,
    w_tail: float,
    n_motors: int,
    kind: str,
) -> list[tuple[float, float]]:
    """Sculpted octagonal/hexagonal hub + nose camera bay + rear VTX/GPS tail."""
    r = hub_r * (0.94 if kind == "top" else 1.0)
    x_visor = x_front + (12.0 if kind == "top" else 0.0)
    x_tail = -x_rear + (1.5 if kind == "mid" else 0.0)
    # Build polygon CCW around center, blending hub points with nose & tail tabs
    pts: list[tuple[float, float]] = []
    # Nose tab (+X)
    pts.append((x_visor, -w_nose * 0.80))
    pts.append((x_front - 8.0, -w_nose))
    # Lower arc (-Y side) from -40 deg down to -140 deg
    n_arc = max(4, n_motors)
    for k in range(n_arc + 1):
        ang = math.radians(-42.0 - 96.0 * (k / n_arc))
        pts.append((r * math.cos(ang), r * math.sin(ang)))
    # Tail tab (-X)
    pts.append((x_tail + 10.0, -w_tail))
    pts.append((x_tail, -w_tail * 0.80))
    pts.append((x_tail, w_tail * 0.80))
    pts.append((x_tail + 10.0, w_tail))
    # Upper arc (+Y side) from +140 deg down to +40 deg
    for k in range(n_arc + 1):
        ang = math.radians(138.0 - 96.0 * (k / n_arc))
        pts.append((r * math.cos(ang), r * math.sin(ang)))
    pts.append((x_front - 8.0, w_nose))
    pts.append((x_visor, w_nose * 0.80))
    return fillet_polygon(pts, radius=8.0, arc_segs=6)


def compute_frame_params(args: argparse.Namespace, spec: dict[str, Any]) -> FrameParams:
    warnings: list[str] = []

    name = args.name or spec.get("name") or f"UAV_{args.n_motors or spec.get('n_motors', 4)}m_{int(args.prop_in or spec.get('prop_in', 10))}in"
    mass_kg = float(args.mass_kg if args.mass_kg is not None else spec.get("mass_kg", 2.4))
    n_motors = int(args.n_motors if args.n_motors is not None else spec.get("n_motors", 4))
    if n_motors not in (4, 6, 8):
        raise ValueError(f"n_motors must be 4, 6, or 8; got {n_motors}")
    prop_in = float(args.prop_in if args.prop_in is not None else spec.get("prop_in", 10.0))
    prop_mm = prop_in * 25.4
    prop_r = prop_mm / 2.0

    layout = (args.layout or spec.get("layout") or "x").lower()
    if layout == "deadcat" and n_motors != 4:
        warnings.append(f"Deadcat layout is designed for 4 motors; switching {n_motors}-motor frame to symmetric X.")
        layout = "x"

    mount_str = args.motor_mount_mm or spec.get("motor_mount_mm") or ("16x16" if prop_in <= 6.0 else ("19x19" if prop_in <= 11.5 else "25x25"))
    mx, my = parse_dims_str(mount_str, 2)

    payload_g = float(args.payload_g if args.payload_g is not None else spec.get("payload_g", 0.0))
    if args.battery_mm:
        bat_l, bat_w, bat_h = parse_dims_str(args.battery_mm, 3)
    elif spec.get("battery_mm"):
        bat_l, bat_w, bat_h = parse_dims_str(spec["battery_mm"], 3)
    elif isinstance(spec.get("battery"), dict) and spec["battery"].get("dimensions_mm"):
        bat_l, bat_w, bat_h = parse_dims_str(spec["battery"]["dimensions_mm"], 3)
    else:
        # Sensible battery sizing from prop class & mass
        if prop_in <= 6.0:
            bat_l, bat_w, bat_h = 78.0, 38.0, 36.0
        elif prop_in <= 8.5:
            bat_l, bat_w, bat_h = 132.0, 44.0, 42.0
        elif prop_in <= 11.0:
            bat_l, bat_w, bat_h = 148.0, 50.0, 46.0
        else:
            bat_l, bat_w, bat_h = 178.0, 68.0, 58.0

    # Ensure length >= width for longitudinal mounting
    if bat_w > bat_l:
        bat_l, bat_w = bat_w, bat_l

    cells = 6 if prop_in >= 6.5 else 4
    if isinstance(spec.get("battery"), dict) and spec["battery"].get("cells"):
        cells = int(spec["battery"]["cells"])

    # Determine battery placement: if heavy payload (>200 g), sling payload under belly & put battery on top plate
    if args.battery_mount:
        battery_mount = args.battery_mount
    elif payload_g >= 200.0:
        battery_mount = "top"
    else:
        battery_mount = "bottom"

    if payload_g > 0:
        # Estimate payload envelope from mass (~1.15 g/cm^3 -> compact EO/delivery box)
        vol_cm3 = max(120.0, payload_g / 1.15)
        pl_h = max(36.0, min(72.0, (vol_cm3 * 0.45) ** (1.0 / 3.0) * 1.05))
        pl_w = max(56.0, min(92.0, (vol_cm3 / pl_h) ** 0.5 * 0.90))
        pl_l = max(68.0, min(128.0, vol_cm3 / (pl_h * pl_w) * 1000.0))
        payload_mm = (round(pl_l, 1), round(pl_w, 1), round(pl_h, 1))
    else:
        payload_mm = (0.0, 0.0, 0.0)

    # Structural plate & arm thicknesses scaled by prop & mass
    t_bot = float(args.plate_thick_mm) if args.plate_thick_mm else (2.5 if prop_in <= 8.5 and mass_kg < 3.0 else 3.0)
    t_mid = 2.0 if t_bot <= 2.5 else 2.5
    t_top = 2.0 if t_bot <= 2.5 else 2.5
    if args.arm_thick_mm:
        t_arm = float(args.arm_thick_mm)
    elif prop_in <= 5.5:
        t_arm = 4.5
    elif prop_in <= 8.5:
        t_arm = 5.0
    elif prop_in <= 11.5:
        t_arm = 5.5
    else:
        t_arm = 6.5
    if n_motors >= 6 and mass_kg > 3.5:
        t_arm = max(t_arm, 6.0)

    standoff_h = float(args.standoff_h_mm) if args.standoff_h_mm else (32.0 if prop_in <= 6.5 else (35.0 if prop_in <= 10.5 else 40.0))

    # Z plane stack
    z_bot_top = t_bot
    z_arm_bot = z_bot_top
    z_arm_top = z_arm_bot + t_arm
    z_mid_bot = z_arm_top
    z_mid_top = z_mid_bot + t_mid
    z_top_bot = z_mid_top + standoff_h
    z_top_top = z_top_bot + t_top

    # Motor physical size estimate scaled to prop diameter
    if prop_in <= 5.5:
        motor_od, motor_h = 28.0, 20.0
    elif prop_in <= 8.5:
        motor_od, motor_h = 34.0, 22.0
    elif prop_in <= 11.5:
        motor_od, motor_h = 38.0, 27.0
    else:
        motor_od, motor_h = 46.0, 32.0
    prop_z = z_arm_top + motor_h + 2.5

    # Body footprint dimensions
    cam_inner_w = 20.0  # 19x19mm camera + 0.5mm/side clearance
    w_nose = cam_inner_w / 2.0 + 7.5  # 17.5 mm half-width -> 35 mm wide nose
    w_tail = max(24.0, 22.0)

    stack_x = 0.0
    vtx_x = -46.0 if prop_in >= 7.0 else -38.0
    x_rear = abs(vtx_x) + 34.0  # accommodates VTX bay + antenna bulkhead + ELRS tab
    if battery_mount == "top":
        x_rear = max(x_rear, bat_l / 2.0 + 30.0)  # room behind top battery for GPS mast!
    cam_x = 68.0 if prop_in >= 7.0 else 56.0
    if battery_mount == "bottom":
        cam_x = max(cam_x, bat_l / 2.0 + 18.0)  # clear ahead of belly battery? Wait, battery is below plate so still keep camera lens proud!
        cam_x = min(cam_x, 96.0)
    else:
        cam_x = max(cam_x, bat_l / 2.0 + 14.0)
        cam_x = min(cam_x, 96.0)
    x_front = cam_x + 15.0

    # Body width: wide enough for 30.5x30.5 stack + arm clamp bolts + strap channels
    body_half_w = max(36.0, bat_w / 2.0 + 10.0)
    if prop_in >= 9.0:
        body_half_w = max(body_half_w, 40.0)
    if battery_mount == "top":
        # Make top plate sleek around battery strap width
        body_half_w = max(body_half_w, min(46.0, bat_w / 2.0 + 11.0))

    hub_r = max(56.0, body_half_w + 18.0, 62.0 if n_motors == 6 else 72.0)
    if n_motors == 8:
        hub_r = max(hub_r, 82.0)

    # Arm angles & root anchor points
    if n_motors == 4:
        if layout == "deadcat":
            # Front arms swept wide (+/-58 deg) for clean camera FOV, rear at +/-142 deg
            arm_angles = [58.0, -58.0, 142.0, -142.0]
        else:
            arm_angles = [45.0, -45.0, 135.0, -135.0]
    elif n_motors == 6:
        arm_angles = [30.0, 90.0, 150.0, -150.0, -90.0, -30.0]
    else:  # 8
        arm_angles = [22.5 + 45.0 * k for k in range(8)]

    arm_root_w = 24.0 if prop_in <= 6.5 else (28.0 if prop_in <= 11.5 else 32.0)
    arm_mid_w = 18.0 if prop_in <= 6.5 else (22.0 if prop_in <= 11.5 else 26.0)
    include_25x25 = prop_in >= 7.0 or max(mx, my) >= 22.0
    # Radial distance of 25x25 M3 corner holes is 12.5*sqrt(2) = 17.68 mm; add 5.3 mm edge margin -> 23.0 mm
    arm_tip_r = max(23.5 if include_25x25 else 19.5, motor_od / 2.0 + 3.0)

    # Anchor circle radius inside the frame body (outside central 30.5x30.5 stack: diagonal half = 21.5 mm!)
    anchor_r = 34.0 if n_motors == 4 else (hub_r - 22.0)
    arm_anchors: list[tuple[float, float]] = []
    for ang in arm_angles:
        a = math.radians(ang)
        if n_motors == 4:
            # Anchor near front/rear wide shoulders so root clamp bolts sit snugly inside frame lobes
            ax = math.copysign(32.0, math.cos(a))
            ay = math.copysign(24.0, math.sin(a))
            arm_anchors.append((ax, ay))
        else:
            arm_anchors.append((anchor_r * math.cos(a), anchor_r * math.sin(a)))

    # Build plate outer polygons BEFORE solving wheelbase so clearance solver checks EXACT plate edges!
    if n_motors == 4:
        bot_outer = _make_body_outer_quad(x_front, x_rear, body_half_w, w_nose, w_tail, arm_anchors, arm_angles, "bottom")
        mid_outer = _make_body_outer_quad(x_front, x_rear, body_half_w, w_nose, w_tail, arm_anchors, arm_angles, "mid")
        top_outer = _make_body_outer_quad(x_front, x_rear, body_half_w, w_nose, w_tail, arm_anchors, arm_angles, "top")
    else:
        bot_outer = _make_body_outer_hub(hub_r, x_front, x_rear, w_nose, w_tail, n_motors, "bottom")
        mid_outer = _make_body_outer_hub(hub_r, x_front, x_rear, w_nose, w_tail, n_motors, "mid")
        top_outer = _make_body_outer_hub(hub_r, x_front, x_rear, w_nose, w_tail, n_motors, "top")

    # GPS mast placement (rear centerline on top plate, clear of battery if battery is top-mounted!)
    if battery_mount == "top":
        gps_x = min(-x_rear + 18.0, -(bat_l / 2.0 + 18.0))
    else:
        gps_x = -x_rear + 20.0
    # Ensure gps_x is strictly inside top_outer
    gps_x = max(gps_x, -x_rear + 18.0)
    gps_mast_h = 72.0 if prop_in <= 8.0 else 88.0

    # Battery & payload center positions (reserve 5.5mm under bottom_plate for skid_crossbar bridge!)
    pad_t = 6.0
    if battery_mount == "bottom":
        bat_center = (0.0, 0.0, -pad_t - bat_h / 2.0)
        pl_center = (0.0, 0.0, -pad_t - bat_h - payload_mm[2] / 2.0 - 6.0) if payload_g > 0 else (0.0, 0.0, 0.0)
    else:
        bat_center = (10.0 if (10.0 + bat_l / 2.0 < x_front - 6.0) else 0.0, 0.0, z_top_top + 3.0 + bat_h / 2.0)
        # Re-check GPS clearance behind shifted battery
        gps_x = min(gps_x, bat_center[0] - bat_l / 2.0 - 16.0)
        gps_x = max(gps_x, -x_rear + 14.0)
        pl_center = (0.0, 0.0, -pad_t - payload_mm[2] / 2.0) if payload_g > 0 else (0.0, 0.0, 0.0)

    # Landing skids: sit outboard of lowest belly item with >= 26 mm ground clearance
    belly_item_half_w = max(bat_w / 2.0 if battery_mount == "bottom" else 0.0, payload_mm[1] / 2.0 if payload_g > 0 else 0.0)
    skid_y = max(38.0, belly_item_half_w + 15.0)
    skid_foot_d = 12.0 if prop_in <= 11.0 else 14.0
    if battery_mount == "bottom" and payload_g > 0:
        lowest_belly_z = pl_center[2] - payload_mm[2] / 2.0
    elif battery_mount == "bottom":
        lowest_belly_z = bat_center[2] - bat_h / 2.0 - 3.0  # include battery_tray thickness
    elif payload_g > 0:
        lowest_belly_z = pl_center[2] - payload_mm[2] / 2.0 - 3.0
    else:
        lowest_belly_z = -t_bot
    z_ground = lowest_belly_z - 28.0  # 28 mm clearance (gate >= 20 mm)

    # ------------------------------------------------------------------
    # Iterative Wheelbase / Arm Length Solver (zero collisions guaranteed!)
    # ------------------------------------------------------------------
    def _motor_positions_for_arm_len(a_len: float) -> list[tuple[float, float]]:
        pos = []
        for (ax, ay), ang in zip(arm_anchors, arm_angles):
            a = math.radians(ang)
            pos.append((ax + a_len * math.cos(a), ay + a_len * math.sin(a)))
        return pos

    # Start from requested or theoretical minimum arm length
    target_p2p = 24.0  # aim above 20 mm gate
    target_p2b = 18.0  # aim above 12 mm gate
    user_wb = float(args.wheelbase_mm) if args.wheelbase_mm else (float(spec["wheelbase_mm"]) if spec.get("wheelbase_mm") else None)

    min_sin = math.sin(math.pi / n_motors)
    r_init = (prop_mm + target_p2p) / (2.0 * min_sin)
    arm_len = max(90.0, r_init - anchor_r)
    if user_wb:
        arm_len = max(arm_len, (user_wb / 2.0) - anchor_r)

    # Sample key obstacle points along plate boundaries, battery corners, GPS mast
    obs_pts: list[tuple[float, float, float]] = []  # (x, y, z_rel_flag)
    for poly in (bot_outer, top_outer):
        for px, py in poly:
            obs_pts.append((px, py, 1.0))
    # Front visor corners explicitly
    obs_pts.extend([(x_front + 12.0, w_nose, 1.0), (x_front + 12.0, -w_nose, 1.0)])
    # Battery box corners if battery sits at top or overlaps prop Z vertically
    bx0, bx1 = bat_center[0] - bat_l / 2.0, bat_center[0] + bat_l / 2.0
    by0, by1 = bat_center[1] - bat_w / 2.0, bat_center[1] + bat_w / 2.0
    if bat_center[2] + bat_h / 2.0 > prop_z - 20.0:
        for bx in (bx0, 0.5 * (bx0 + bx1), bx1):
            for by in (by0, by1):
                obs_pts.append((bx, by, 1.0))
    # GPS puck circle edge (if GPS mast isn't well above prop plane)
    gps_r = 18.0
    gps_puck_bot_z = z_top_top + gps_mast_h
    if gps_puck_bot_z < prop_z + 18.0:
        for k in range(12):
            ang = 2.0 * math.pi * k / 12.0
            obs_pts.append((gps_x + gps_r * math.cos(ang), gps_r * math.sin(ang), 1.0))

    # Solve!
    for _ in range(400):
        mpos = _motor_positions_for_arm_len(arm_len)
        ok = True
        # 1. Prop-to-prop
        for i in range(n_motors):
            for j in range(i + 1, n_motors):
                d = math.hypot(mpos[i][0] - mpos[j][0], mpos[i][1] - mpos[j][1]) - prop_mm
                if d < target_p2p:
                    ok = False
                    break
            if not ok:
                break
        # 2. Prop-to-body/top_plate/battery/GPS horizontal clearance
        if ok:
            for mpx, mpy in mpos:
                for ox, oy, _ in obs_pts:
                    d = math.hypot(mpx - ox, mpy - oy) - prop_r
                    if d < target_p2b:
                        ok = False
                        break
                if not ok:
                    break
        # 3. Also deadcat camera FOV (±32° horizontal from lens front!)
        if ok and layout == "deadcat":
            lens_x = cam_x + 12.0
            for mpx, mpy in mpos[:2]:
                dx = mpx - lens_x
                dy = abs(mpy)
                if dx > 0:
                    ang_deg = math.degrees(math.atan2(dy, dx))
                    prop_half_ang = math.degrees(math.asin(min(0.95, prop_r / max(prop_r + 1.0, math.hypot(dx, dy)))))
                    if ang_deg - prop_half_ang < 25.0:
                        ok = False
                        break
        if ok:
            break
        arm_len += 2.0

    arm_len = round(arm_len, 1)
    motor_positions = _motor_positions_for_arm_len(arm_len)
    # Effective wheelbase = max diagonal motor-to-motor span (standard FPV definition!)
    wb = 0.0
    for i in range(n_motors):
        for j in range(i + 1, n_motors):
            wb = max(wb, math.hypot(motor_positions[i][0] - motor_positions[j][0], motor_positions[i][1] - motor_positions[j][1]))
    wb = round(wb, 1)

    if user_wb and wb > user_wb + 2.0:
        warnings.append(f"Requested wheelbase {user_wb:.0f} mm raised automatically to {wb:.1f} mm for prop/body clearance.")

    # Standoff coordinates (perimeter M3xstandoff_h aluminum/printed posts, strictly clear of arms & stack!)
    if n_motors == 4:
        standoff_xy = [
            (cam_x - 3.0, -(cam_inner_w / 2.0 + 3.5)),
            (cam_x - 3.0, +(cam_inner_w / 2.0 + 3.5)),
            (22.0, -(body_half_w - 6.5)),
            (22.0, +(body_half_w - 6.5)),
            (-22.0, -(body_half_w - 6.5)),
            (-22.0, +(body_half_w - 6.5)),
            (-x_rear + 14.0, -(w_tail - 5.5)),
            (-x_rear + 14.0, +(w_tail - 5.5)),
        ]
    else:
        standoff_xy = [
            (cam_x - 3.0, -(cam_inner_w / 2.0 + 3.5)),
            (cam_x - 3.0, +(cam_inner_w / 2.0 + 3.5)),
            (-x_rear + 14.0, -(w_tail - 5.5)),
            (-x_rear + 14.0, +(w_tail - 5.5)),
        ]
        # Between adjacent arms on hub circle
        for k in range(n_motors):
            a_mid = math.radians(0.5 * (arm_angles[k] + arm_angles[(k + 1) % n_motors]))
            if k == n_motors - 1 and arm_angles[0] > arm_angles[-1]:
                pass
            # Avoid front nose / tail clash
            sx, sy = (hub_r - 12.0) * math.cos(a_mid), (hub_r - 12.0) * math.sin(a_mid)
            if abs(sy) > 18.0:
                standoff_xy.append((round(sx, 2), round(sy, 2)))

    # Ensure every standoff is inside mid_outer & top_outer with margin
    standoff_xy = [
        (round(sx, 2), round(sy, 2)) for sx, sy in standoff_xy
        if signed_dist_point_to_poly(sx, sy, mid_outer) <= -3.0 and signed_dist_point_to_poly(sx, sy, top_outer) <= -3.0
    ]

    cam_z = z_mid_top + standoff_h / 2.0
    xt_type = "XT90" if (mass_kg >= 3.5 or n_motors >= 6 or prop_in >= 11.5) else "XT60"

    return FrameParams(
        name=name,
        mass_kg=mass_kg,
        n_motors=n_motors,
        prop_in=prop_in,
        prop_mm=round(prop_mm, 2),
        layout=layout,
        motor_mount_mm=mount_str,
        mount_x_mm=mx,
        mount_y_mm=my,
        battery_mm=(bat_l, bat_w, bat_h),
        battery_mount=battery_mount,
        payload_g=payload_g,
        payload_mm=payload_mm,
        plate_thick_mm=t_bot,
        mid_thick_mm=t_mid,
        top_thick_mm=t_top,
        arm_thick_mm=t_arm,
        standoff_h_mm=standoff_h,
        wheelbase_mm=wb,
        arm_angles_deg=arm_angles,
        arm_anchors_xy=arm_anchors,
        motor_positions_xy=motor_positions,
        arm_length_mm=arm_len,
        arm_root_width_mm=arm_root_w,
        arm_mid_width_mm=arm_mid_w,
        arm_tip_r_mm=arm_tip_r,
        include_25x25=include_25x25,
        x_front_mm=x_front,
        x_rear_mm=x_rear,
        body_half_w_mm=body_half_w,
        hub_radius_mm=hub_r,
        cam_x_mm=cam_x,
        cam_z_mm=cam_z,
        cam_inner_w_mm=cam_inner_w,
        stack_x_mm=stack_x,
        vtx_x_mm=vtx_x,
        gps_x_mm=round(gps_x, 2),
        gps_mast_h_mm=gps_mast_h,
        skid_y_mm=round(skid_y, 2),
        skid_foot_d_mm=skid_foot_d,
        z_ground_mm=round(z_ground, 2),
        motor_od_mm=motor_od,
        motor_h_mm=motor_h,
        prop_z_mm=round(prop_z, 2),
        z_bot_top=z_bot_top,
        z_arm_bot=z_arm_bot,
        z_arm_top=z_arm_top,
        z_mid_bot=z_mid_bot,
        z_mid_top=z_mid_top,
        z_top_bot=z_top_bot,
        z_top_top=z_top_top,
        standoff_xy=standoff_xy,
        bottom_outer_pts=bot_outer,
        top_outer_pts=top_outer,
        mid_outer_pts=mid_outer,
        battery_center_xyz=bat_center,
        payload_center_xyz=pl_center,
        xt_type=xt_type,
        cells=cells,
        warnings=warnings,
    )


# ---------------------------------------------------------------------------
# 2D Spec Builders (Plates, Arm, Camera Side Plates, Skids, VTX Bulkhead)
# ---------------------------------------------------------------------------

def _arm_root_bolt_positions_local(p: FrameParams) -> list[tuple[float, float]]:
    """3x M3 structural root bolts along local arm frame (root anchor at x=0, arm extends +X)."""
    off_y = p.arm_root_width_mm * 0.27
    return [
        (0.0, 0.0),         # inner center pin/bolt
        (10.5, +off_y),     # outer left M3 bolt
        (10.5, -off_y),     # outer right M3 bolt
    ]


def _transform_local_to_global(lx: float, ly: float, anchor: tuple[float, float], angle_deg: float) -> tuple[float, float]:
    a = math.radians(angle_deg)
    ca, sa = math.cos(a), math.sin(a)
    return (anchor[0] + lx * ca - ly * sa, anchor[1] + lx * sa + ly * ca)


def _add_dual_stack_holes(holes: list[tuple[float, float, float]], cx: float, cy: float, r_m3: float = 1.65) -> None:
    """Dual 30.5x30.5 mm AND 20x20 mm M3 stack patterns."""
    for half in (15.25, 10.0):
        for sx in (-half, half):
            for sy in (-half, half):
                holes.append((cx + sx, cy + sy, r_m3))


def _add_vtx_holes(holes: list[tuple[float, float, float]], cx: float, cy: float, r_m3: float = 1.65) -> None:
    """Dual 25.5x25.5 mm (AIO/HD VTX) AND 20x20 mm M3 patterns."""
    for half in (12.75, 10.0):
        for sx in (-half, half):
            for sy in (-half, half):
                holes.append((cx + sx, cy + sy, r_m3))


def build_arm_spec(p: FrameParams) -> Plate2DSpec:
    """Canonical motor arm in local frame: root centered at (0,0), extends along +X to motor center (arm_length_mm, 0)."""
    L = p.arm_length_mm
    rw = p.arm_root_width_mm / 2.0
    mw = p.arm_mid_width_mm / 2.0
    tr = p.arm_tip_r_mm
    r_back = 9.0

    # Tapered outer profile blending cleanly into circular motor mount pad
    # Pad tangent join near x = L - tr * 0.55
    x_join = L - tr * 0.58
    y_join = math.sqrt(max(4.0, tr * tr - (L - x_join) ** 2))
    outer_raw: list[tuple[float, float]] = [
        (-r_back, -rw * 0.72),
        (0.0, -rw),
        (20.0, -rw * 0.94),
        (x_join, -max(mw * 0.88, y_join * 0.82)),
    ]
    # Motor mount circular arc around (L, 0) from -120° CCW to +120°
    n_arc = 22
    for s in range(n_arc + 1):
        ang = math.radians(-122.0 + 244.0 * (s / n_arc))
        outer_raw.append((L + tr * math.cos(ang), tr * math.sin(ang)))
    outer_raw.extend([
        (x_join, +max(mw * 0.88, y_join * 0.82)),
        (20.0, +rw * 0.94),
        (0.0, +rw),
        (-r_back, +rw * 0.72),
    ])
    outer = fillet_polygon(outer_raw, radius=4.5, arc_segs=5)

    holes: list[tuple[float, float, float]] = []
    motor_holes: list[tuple[float, float, float]] = []
    slots: list[list[tuple[float, float]]] = []
    cutouts: list[list[tuple[float, float]]] = []

    # 3x M3 root clamp bolts (sandwiched between bottom_plate & mid_plate!) + alignment dowel
    for bx, by in _arm_root_bolt_positions_local(p):
        holes.append((bx, by, 1.65))
    holes.append((-4.2, 0.0, 1.35))  # M2.5 anti-twist alignment pin

    # Center shaft / circlip relief hole (Ø9.0 mm)
    motor_holes.append((L, 0.0, 4.5))

    # Universal 16x16 - 19x19 M3 radial slots on ±45° axes!
    # Square 16x16 -> r = 8*sqrt(2) = 11.31 mm; Square 19x19 -> r = 9.5*sqrt(2) = 13.44 mm
    r_inner = 11.31
    r_outer = 13.44
    slot_len = (r_outer - r_inner) + 3.2
    r_mid = 0.5 * (r_inner + r_outer)
    for ang_deg in (45.0, 135.0, 225.0, 315.0):
        a = math.radians(ang_deg)
        sx = L + r_mid * math.cos(a)
        sy = r_mid * math.sin(a)
        slots.append(slot_pts(sx, sy, slot_len, 3.2, angle_deg=ang_deg, segs=6))

    # 25x25 mm M3 discrete holes on 0°/90°/180°/270° axes (rotated 45° relative to 16-19 slots -> zero web clash!)
    if p.include_25x25:
        r25 = 12.5 * math.sqrt(2.0)  # 17.68 mm
        for ang_deg in (0.0, 90.0, 180.0, 270.0):
            a = math.radians(ang_deg)
            motor_holes.append((L + r25 * math.cos(a), r25 * math.sin(a), 1.65))

    # ESC cooling tray mounting holes (2x M3) at ~62% along arm (in prop downwash zone!)
    esc_x = max(54.0, min(L - tr - 22.0, 0.62 * L))
    esc_tray_len = 32.0
    if L - tr - 32.0 > 42.0:
        holes.append((esc_x - 10.0, 0.0, 1.35))
        holes.append((esc_x + 10.0, 0.0, 1.35))

    # Zip-tie wire-management slots along arm flanks (avoid root bolts & ESC bay!)
    tie_xs = [28.0]
    if esc_x + 24.0 < L - tr - 10.0:
        tie_xs.append(esc_x + 21.0)
    if esc_x - 24.0 > 38.0:
        tie_xs.append(esc_x - 21.0)
    for tx in tie_xs:
        local_hw = mw + (rw - mw) * max(0.0, 1.0 - tx / max(1.0, L))
        ty = local_hw - 3.6
        if ty > 3.8:
            for side in (-1.0, 1.0):
                s = slot_pts(tx, side * ty, 8.0, 2.2, angle_deg=0.0, segs=5)
                if cutout_is_safe(s, outer, holes + motor_holes, cutouts + slots, wall_margin=1.8, hole_margin=1.8, cut_margin=1.8):
                    slots.append(s)

    # Truss / Lightening pockets cleanly split INBOARD & OUTBOARD of the ESC cooling bay!
    beam_start = 34.0  # clear of root zip-tie slots at x=28
    beam_end = L - tr - 6.0
    has_esc_bay = (L - tr - 32.0) > 42.0
    sub_spans: list[tuple[float, float]] = []
    if has_esc_bay:
        if (esc_x - 27.0) - beam_start >= 14.0:
            sub_spans.append((beam_start, esc_x - 27.0))
        if beam_end - (esc_x + 27.0) >= 14.0:
            sub_spans.append((esc_x + 27.0, beam_end))
    elif beam_end - beam_start >= 14.0:
        sub_spans.append((beam_start, beam_end))

    for sp_a, sp_b in sub_spans:
        span_len = sp_b - sp_a
        n_pk = max(1, min(3, int(span_len // 28.0)))
        step = span_len / n_pk
        for k in range(n_pk):
            px0 = sp_a + k * step + 1.5
            px1 = sp_a + (k + 1) * step - 1.5
            pcx = 0.5 * (px0 + px1)
            plen = px1 - px0
            if plen < 10.0:
                continue
            frac = min(1.0, pcx / max(1.0, L))
            half_h = (rw * (1.0 - frac) + mw * frac) - 3.6
            if half_h < 2.8:
                continue
            pkt = slot_pts(pcx, 0.0, plen, min(2.0 * half_h, plen * 0.90), angle_deg=0.0, segs=7)
            if cutout_is_safe(pkt, outer, holes + motor_holes, cutouts + slots, wall_margin=2.4, hole_margin=2.0, cut_margin=2.2):
                cutouts.append(pkt)

    labels = [
        (L * 0.3, 0.0, f"ARM_{p.arm_length_mm:.0f}mm_t{p.arm_thick_mm:.1f}"),
        (L, tr - 2.2, "16-19/25x25"),
    ]
    return Plate2DSpec(
        name="arm_0",
        outer=outer,
        cutouts=cutouts,
        holes=holes,
        motor_holes=motor_holes,
        slots=slots,
        thickness=p.arm_thick_mm,
        material="CF_3K",
        qty=p.n_motors,
        labels=labels,
    )


def build_plate_spec(p: FrameParams, kind: str) -> Plate2DSpec:
    """Build bottom_plate, mid_plate, or top_plate."""
    if kind == "bottom":
        outer = list(p.bottom_outer_pts)
        thick = p.plate_thick_mm
    elif kind == "mid":
        outer = list(p.mid_outer_pts)
        thick = p.mid_thick_mm
    elif kind == "top":
        outer = list(p.top_outer_pts)
        thick = p.top_thick_mm
    else:
        raise ValueError(kind)

    holes: list[tuple[float, float, float]] = []
    slots: list[list[tuple[float, float]]] = []
    cutouts: list[list[tuple[float, float]]] = []
    labels: list[tuple[float, float, str]] = []

    # 1. Perimeter standoff holes (all 3 plates share them!)
    for sx, sy in p.standoff_xy:
        holes.append((sx, sy, 1.65))

    # 2. Arm root clamp bolt pattern (bottom_plate & mid_plate ONLY!)
    if kind in ("bottom", "mid"):
        local_bolts = _arm_root_bolt_positions_local(p)
        for anchor, ang in zip(p.arm_anchors_xy, p.arm_angles_deg):
            for bx, by in local_bolts:
                gx, gy = _transform_local_to_global(bx, by, anchor, ang)
                if signed_dist_point_to_poly(gx, gy, outer) <= -2.2:
                    holes.append((gx, gy, 1.65))
            # Anti-twist pin hole
            gx, gy = _transform_local_to_global(-4.2, 0.0, anchor, ang)
            if signed_dist_point_to_poly(gx, gy, outer) <= -2.2:
                holes.append((gx, gy, 1.35))

    # 3. Dual central FC/ESC/PDB stack mounting patterns (30.5x30.5 & 20x20 M3)
    if kind in ("bottom", "mid"):
        _add_dual_stack_holes(holes, p.stack_x_mm, 0.0, r_m3=1.65)
        # Rear VTX bay dual pattern (25.5x25.5 & 20x20 M3)
        _add_vtx_holes(holes, p.vtx_x_mm, 0.0, r_m3=1.65)

    # 4. Landing skid crossbar mount bolt pattern (2x transverse crossbars at x=±24 mm on bottom_plate!)
    if kind == "bottom":
        for sx in (-24.0, 24.0):
            for sy in (-16.0, 16.0):
                if signed_dist_point_to_poly(sx, sy, outer) <= -2.8:
                    holes.append((sx, sy, 1.65))
        # Battery tray mount bolts (4x M3 around center belly)
        for bx in (-36.0, 36.0):
            for by in (-14.0, 14.0):
                if signed_dist_point_to_poly(bx, by, outer) <= -2.8:
                    holes.append((bx, by, 1.65))

    # 5. Battery strap slots (2 transverse pairs on bottom_plate AND top_plate!)
    if kind in ("bottom", "top"):
        strap_w = 22.0 if p.prop_in >= 7.0 else 18.0
        strap_t = 4.0
        strap_xs = (-24.0, 24.0) if p.prop_in >= 7.0 else (-18.0, 18.0)
        strap_y = max(18.0, min(p.body_half_w_mm - 9.0, p.battery_mm[1] / 2.0 + 4.0))
        if p.n_motors >= 6:
            strap_y = min(p.hub_radius_mm - 16.0, max(20.0, p.battery_mm[1] / 2.0 + 4.0))
        for sx in strap_xs:
            for side in (-1.0, 1.0):
                s = slot_pts(sx, side * strap_y, strap_w, strap_t, angle_deg=0.0, segs=6)
                if cutout_is_safe(s, outer, holes, cutouts + slots, wall_margin=2.8, hole_margin=2.0, cut_margin=2.2):
                    slots.append(s)

    # 6. Camera cage mounting tab holes (bottom_plate, mid_plate & top_plate!)
    cam_w_half = p.cam_inner_w_mm / 2.0 + 1.25  # centerline of cam_plate_L / R
    for cx in (p.cam_x_mm - 8.0, p.cam_x_mm + 4.0):
        for side in (-1.0, 1.0):
            sy = side * cam_w_half
            if signed_dist_point_to_poly(cx, sy, outer) <= -2.5:
                s = slot_pts(cx, sy, 8.0, 2.8, angle_deg=0.0, segs=5)
                if cutout_is_safe(s, outer, holes, cutouts + slots, wall_margin=2.0, hole_margin=1.6, cut_margin=1.6):
                    slots.append(s)

    # 7. GPS mast base 4x M3 holes & VTX rear cooling vents on top_plate
    if kind == "top":
        for dx in (-8.5, 8.5):
            for dy in (-8.5, 8.5):
                gx, gy = p.gps_x_mm + dx, dy
                if signed_dist_point_to_poly(gx, gy, outer) <= -2.8:
                    holes.append((gx, gy, 1.65))
        # Center GPS wire pass-through hole
        if signed_dist_point_to_poly(p.gps_x_mm, 0.0, outer) <= -4.0:
            holes.append((p.gps_x_mm, 0.0, 3.0))
        # Action-cam / GoPro strap slot near front visor
        if p.cam_x_mm - 18.0 > 24.0:
            for side in (-1.0, 1.0):
                gs = slot_pts(p.cam_x_mm - 20.0, side * 12.0, 14.0, 3.6, angle_deg=0.0, segs=5)
                if cutout_is_safe(gs, outer, holes, cutouts + slots, wall_margin=2.8, hole_margin=2.0, cut_margin=2.0):
                    slots.append(gs)
        # Cooling vent louver slots over FC & VTX
        for vx in (p.stack_x_mm - 10.0, p.stack_x_mm, p.stack_x_mm + 10.0, p.vtx_x_mm - 6.0, p.vtx_x_mm + 4.0):
            vl = slot_pts(vx, 0.0, 26.0, 4.2, angle_deg=90.0, segs=5)
            if cutout_is_safe(vl, outer, holes, cutouts + slots, wall_margin=3.0, hole_margin=2.4, cut_margin=2.5):
                slots.append(vl)

    # 8. VTX rear bulkhead mounting tab slots on mid_plate & top_plate
    if kind in ("mid", "top"):
        bx = -p.x_rear_mm + 7.5
        for side in (-1.0, 1.0):
            s = slot_pts(bx, side * 11.0, 8.0, 2.8, angle_deg=90.0, segs=4)
            if cutout_is_safe(s, outer, holes, cutouts + slots, wall_margin=2.2, hole_margin=1.8, cut_margin=1.8):
                slots.append(s)

    # 9. Structural lightening cutouts (automatically vetted for safe wall & hole margins!)
    cand_rects = [
        (p.stack_x_mm, 0.0, 14.0, 14.0, 3.0),
        (26.0, 0.0, 14.0, 24.0, 4.0),
        (-24.0, 0.0, 14.0, 24.0, 4.0),
        (p.cam_x_mm - 26.0, 0.0, 14.0, 18.0, 4.0),
        (p.vtx_x_mm + 20.0, 0.0, 12.0, 18.0, 4.0),
    ]
    if p.n_motors >= 6:
        for k in range(p.n_motors):
            ang = math.radians(p.arm_angles_deg[k] + 180.0 / p.n_motors)
            rr = p.hub_radius_mm * 0.56
            cx, cy = rr * math.cos(ang), rr * math.sin(ang)
            if abs(cx) > 22.0 or abs(cy) > 22.0:
                cand_rects.append((cx, cy, 14.0, 14.0, 4.0))
    for cx, cy, w, h, r in cand_rects:
        poly = rounded_rect_pts(cx, cy, w, h, r, segs=5)
        if cutout_is_safe(poly, outer, holes, cutouts + slots, wall_margin=3.5, hole_margin=2.8, cut_margin=3.0):
            cutouts.append(poly)

    labels.append((0.0, p.body_half_w_mm - 4.0, f"{kind.upper()}_PLATE_t{thick:.1f}mm"))
    return Plate2DSpec(
        name=f"{kind}_plate",
        outer=outer,
        cutouts=cutouts,
        holes=holes,
        slots=slots,
        thickness=thick,
        material="CF_3K",
        qty=1,
        labels=labels,
    )


def build_cam_plate_spec(p: FrameParams, side_label: str = "L") -> Plate2DSpec:
    """
    Side plate for 19x19mm FPV/EO camera cage.
    Built flat in XY where local X = frame +X (offset to cam_x), local Y = frame +Z (from z_mid_top to z_top_bot).
    """
    H = p.standoff_h_mm
    half_len = 16.0  # spans cam_x - 16 .. cam_x + 16
    t_tab = p.mid_thick_mm
    t_top_tab = p.top_thick_mm
    # Main body from Y=0 to Y=H, with front beveled bumper and two interlocking tabs at top & bottom!
    outer_raw = [
        (-half_len, 0.0),
        (-6.0, 0.0),
        (-6.0, -t_tab),
        (2.0, -t_tab),
        (2.0, 0.0),
        (6.0, 0.0),
        (6.0, -t_tab),
        (11.0, -t_tab),
        (11.0, 0.0),
        (half_len - 2.0, 0.0),
        (half_len + 5.0, H * 0.25),
        (half_len + 5.0, H * 0.78),
        (half_len - 1.0, H),
        (11.0, H),
        (11.0, H + t_top_tab),
        (6.0, H + t_top_tab),
        (6.0, H),
        (2.0, H),
        (2.0, H + t_top_tab),
        (-6.0, H + t_top_tab),
        (-6.0, H),
        (-half_len, H),
    ]
    # Gentle fillet only on outer corners (skip tab inner steps by using small radius)
    outer = ensure_ccw(outer_raw)

    # 19x19 camera pivot hole + curved 0°-45° tilt adjustment slot!
    piv_x, piv_y = 2.0, H * 0.50
    holes: list[tuple[float, float, float]] = [(piv_x, piv_y, 1.15)]  # M2.2 pivot
    slots: list[list[tuple[float, float]]] = [
        arc_slot_pts(piv_x, piv_y, radius=8.5, width=2.3, a_start_deg=110.0, a_end_deg=160.0, segs=10)
    ]
    # Front lightning notch/window behind pivot
    cutouts: list[list[tuple[float, float]]] = []
    lw = rounded_rect_pts(-10.5, H * 0.50, 5.5, H * 0.45, 2.0, segs=4)
    if cutout_is_safe(lw, outer, holes, cutouts + slots, wall_margin=2.2, hole_margin=1.8, cut_margin=1.8):
        cutouts.append(lw)

    return Plate2DSpec(
        name=f"cam_plate_{side_label}",
        outer=outer,
        cutouts=cutouts,
        holes=holes,
        slots=slots,
        thickness=2.5,
        material="CF_3K",
        qty=1,
        labels=[(0.0, 4.0, f"CAM_19x19_{side_label}")],
    )


def build_skid_spec(p: FrameParams, side_label: str = "L") -> Plate2DSpec:
    """
    A-frame truss landing skid leg (flat CNC/printable side profile).
    Local X = frame +X, Local Y = frame +Z (from y = z_ground + foot_r up to y = 0, bottom of bottom_plate).
    """
    y_bot = p.z_ground_mm + p.skid_foot_d_mm * 0.5
    top_hw = 34.0
    bot_hw = max(62.0, p.battery_mm[0] * 0.50) if p.battery_mount == "bottom" else 68.0
    outer_raw = [
        (-bot_hw, y_bot),
        (+bot_hw, y_bot),
        (+bot_hw - 12.0, y_bot + 10.0),
        (+top_hw, -8.0),
        (+top_hw, 0.0),
        (-top_hw, 0.0),
        (-top_hw, -8.0),
        (-bot_hw + 12.0, y_bot + 10.0),
    ]
    outer = fillet_polygon(outer_raw, radius=4.0, arc_segs=5)
    holes: list[tuple[float, float, float]] = []
    cutouts: list[list[tuple[float, float]]] = []
    # Foot pin/bolt holes attaching rounded TPU runner
    holes.append((-bot_hw + 14.0, y_bot + 4.5, 1.65))
    holes.append((+bot_hw - 14.0, y_bot + 4.5, 1.65))
    # Big truss cutout in center + 2 angled side lightening triangles
    h_skid = abs(y_bot)
    c_mid = fillet_polygon(
        [(-top_hw + 12.0, -11.0), (top_hw - 12.0, -11.0), (bot_hw - 30.0, y_bot + 10.0), (-bot_hw + 30.0, y_bot + 10.0)],
        radius=4.5,
        arc_segs=5,
    )
    if h_skid > 26.0 and cutout_is_safe(c_mid, outer, holes, cutouts, wall_margin=5.5, hole_margin=3.5, cut_margin=4.0):
        cutouts.append(c_mid)
    return Plate2DSpec(
        name=f"skid_{side_label}",
        outer=outer,
        cutouts=cutouts,
        holes=holes,
        thickness=3.5,
        material="CF_3K",
        qty=1,
        labels=[(0.0, -4.0, f"SKID_{side_label}")],
    )


def build_vtx_rear_spec(p: FrameParams) -> Plate2DSpec:
    """Rear vertical VTX/SMA bulkhead sitting between mid_plate and top_plate."""
    H = p.standoff_h_mm
    hw = 17.5
    t_mid, t_top = p.mid_thick_mm, p.top_thick_mm
    outer = ensure_ccw([
        (-hw, 0.0),
        (-13.5, 0.0),
        (-13.5, -t_mid),
        (-8.5, -t_mid),
        (-8.5, 0.0),
        (8.5, 0.0),
        (8.5, -t_mid),
        (13.5, -t_mid),
        (13.5, 0.0),
        (hw, 0.0),
        (hw, H),
        (13.5, H),
        (13.5, H + t_top),
        (8.5, H + t_top),
        (8.5, H),
        (-8.5, H),
        (-8.5, H + t_top),
        (-13.5, H + t_top),
        (-13.5, H),
        (-hw, H),
    ])
    # Dual RP-SMA / SMA antenna bulkhead bores (Ø6.5 mm) + center cooling slot
    holes: list[tuple[float, float, float]] = [
        (-9.5, H * 0.62, 3.3),
        (+9.5, H * 0.62, 3.3),
    ]
    slots: list[list[tuple[float, float]]] = [
        slot_pts(0.0, H * 0.30, 14.0, 5.0, angle_deg=0.0, segs=6),
    ]
    return Plate2DSpec(
        name="vtx_antenna_mount",
        outer=outer,
        holes=holes,
        slots=slots,
        thickness=2.5,
        material="PETG",
        qty=1,
        labels=[(0.0, H * 0.85, "VTX_SMA_BULKHEAD")],
    )


# ---------------------------------------------------------------------------
# DXF Export (layered R2010 CNC-ready)
# ---------------------------------------------------------------------------

def export_spec_to_dxf(spec: Plate2DSpec, out_dxf: Path) -> None:
    import ezdxf

    doc = ezdxf.new("R2010")
    msp = doc.modelspace()
    doc.layers.add("OUTER", color=7)
    doc.layers.add("CUTOUTS", color=4)
    doc.layers.add("SLOTS", color=3)
    doc.layers.add("HOLES_M3", color=1)
    doc.layers.add("MOTOR_HOLES", color=6)
    doc.layers.add("LABELS", color=2)

    msp.add_lwpolyline(spec.outer, close=True, dxfattribs={"layer": "OUTER"})
    for cut in spec.cutouts:
        msp.add_lwpolyline(cut, close=True, dxfattribs={"layer": "CUTOUTS"})
    for sl in spec.slots:
        msp.add_lwpolyline(sl, close=True, dxfattribs={"layer": "SLOTS"})
    for cx, cy, r in spec.holes:
        msp.add_circle((cx, cy), r, dxfattribs={"layer": "HOLES_M3"})
    for cx, cy, r in spec.motor_holes:
        msp.add_circle((cx, cy), r, dxfattribs={"layer": "MOTOR_HOLES"})
    for lx, ly, txt in spec.labels:
        msp.add_text(txt, height=2.2, dxfattribs={"layer": "LABELS", "insert": (lx, ly)})
    doc.saveas(str(out_dxf))


# ---------------------------------------------------------------------------
# build123d Solid Builders
# ---------------------------------------------------------------------------

def spec_to_b3d_solid(spec: Plate2DSpec):
    import build123d as b3d

    with b3d.BuildPart() as bp:
        with b3d.BuildSketch(b3d.Plane.XY):
            b3d.Polygon(*spec.outer, align=None)
            for poly in spec.all_sub_polys():
                b3d.Polygon(*poly, align=None, mode=b3d.Mode.SUBTRACT)
            for cx, cy, r in spec.all_holes():
                with b3d.Locations((cx, cy)):
                    b3d.Circle(r, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=spec.thickness)
    return bp.part


def make_esc_cooling_tray(p: FrameParams):
    """Vented bolt-on PETG ESC cooling cradle mounted on each motor arm."""
    import build123d as b3d

    L, W, H = 30.0, max(16.0, p.arm_mid_width_mm - 1.0), 4.8
    base_t = 2.0
    wall_t = 1.6
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch(b3d.Plane.XY):
            b3d.RectangleRounded(L, W, radius=2.5)
        b3d.extrude(amount=base_t)
        # Side retention lips
        for side in (-1.0, 1.0):
            with b3d.Locations((0.0, side * (W / 2.0 - wall_t / 2.0), base_t)):
                with b3d.BuildSketch(b3d.Plane.XY):
                    b3d.RectangleRounded(L - 4.0, wall_t, radius=0.5)
                b3d.extrude(amount=H - base_t)
        # 2x M3 mount holes matching arm ESC bay (x=±10.0)
        for mx in (-10.0, 10.0):
            with b3d.Locations((mx, 0.0, -0.5)):
                b3d.Cylinder(radius=1.35, height=base_t + 2.0, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN), mode=b3d.Mode.SUBTRACT)
        # Cooling vent slots through base
        for vx in (-4.5, 0.0, 4.5):
            with b3d.Locations((vx, 0.0, -0.5)):
                b3d.Box(2.0, W - 7.5, base_t + 2.0, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN), mode=b3d.Mode.SUBTRACT)
    return bp.part


def make_battery_tray(p: FrameParams):
    """Lightweight PETG battery cradle with side lips, strap slots, lightening pockets."""
    import build123d as b3d

    bat_l, bat_w, _ = p.battery_mm
    tray_l = min(bat_l * 0.72, 98.0)
    tray_w = bat_w + 6.0
    base_t = 2.6
    lip_h = 8.0
    wall = 2.4
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch(b3d.Plane.XY):
            b3d.RectangleRounded(tray_l, tray_w, radius=4.0)
        b3d.extrude(amount=base_t)
        # Side retention lips (+Z upward when resting flat on bed)
        for side in (-1.0, 1.0):
            with b3d.Locations((0.0, side * (tray_w / 2.0 - wall / 2.0), base_t)):
                with b3d.BuildSketch(b3d.Plane.XY):
                    b3d.RectangleRounded(tray_l - 12.0, wall, radius=0.9)
                b3d.extrude(amount=lip_h)
        # Lightening cutouts
        for lx in (-tray_l * 0.25, 0.0, tray_l * 0.25):
            with b3d.Locations((lx, 0.0, -0.5)):
                b3d.Box(tray_l * 0.16, bat_w - 16.0, base_t + 2.0, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN), mode=b3d.Mode.SUBTRACT)
        # 4x M3 countersunk mount holes matching bottom_plate
        for mx in (-36.0, 36.0):
            if abs(mx) < tray_l / 2.0 - 4.0:
                for my in (-14.0, 14.0):
                    with b3d.Locations((mx, my, -0.5)):
                        b3d.Cylinder(radius=1.65, height=base_t + 2.0, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN), mode=b3d.Mode.SUBTRACT)
        # Velcro strap cutouts on lips
        for sx in (-20.0, 20.0):
            for side in (-1.0, 1.0):
                with b3d.Locations((sx, side * (tray_w / 2.0 - wall / 2.0), base_t + 1.5)):
                    b3d.Box(22.0, wall + 2.0, 4.0, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN), mode=b3d.Mode.SUBTRACT)
    return bp.part


def make_gps_mast_base(p: FrameParams):
    """Flanged PETG base collar for rear GPS/compass mast (4x M3 bolts + Ø8.2mm mast socket)."""
    import build123d as b3d

    base_s = 23.0
    base_t = 3.2
    boss_h = 18.0
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch(b3d.Plane.XY):
            b3d.RectangleRounded(base_s, base_s, radius=4.0)
        b3d.extrude(amount=base_t)
        with b3d.Locations((0.0, 0.0, base_t)):
            b3d.Cone(bottom_radius=9.0, top_radius=6.8, height=boss_h, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN))
        # Center cable pass-through bore (through entire base)
        with b3d.Locations((0.0, 0.0, -0.5)):
            b3d.Cylinder(radius=2.8, height=base_t + boss_h + 2.0, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN), mode=b3d.Mode.SUBTRACT)
        # Mast socket (Ø8.3 mm, 14 mm deep from top)
        with b3d.Locations((0.0, 0.0, base_t + boss_h - 14.0)):
            b3d.Cylinder(radius=4.15, height=15.0, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN), mode=b3d.Mode.SUBTRACT)
        # 4x M3 mounting holes
        for dx in (-8.5, 8.5):
            for dy in (-8.5, 8.5):
                with b3d.Locations((dx, dy, -0.5)):
                    b3d.Cylinder(radius=1.65, height=base_t + 2.0, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN), mode=b3d.Mode.SUBTRACT)
    return bp.part


def make_gps_puck_mount():
    """Elevated circular PETG GPS/compass platform atop Ø8mm mast."""
    import build123d as b3d

    with b3d.BuildPart() as bp:
        # Stem socket down
        b3d.Cylinder(radius=6.2, height=10.0, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN))
        # Platform disk
        with b3d.Locations((0.0, 0.0, 10.0)):
            b3d.Cylinder(radius=18.0, height=3.0, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN))
        # Raised retaining rim around perimeter
        with b3d.Locations((0.0, 0.0, 13.0)):
            b3d.Cylinder(radius=18.0, height=2.2, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN))
            b3d.Cylinder(radius=15.6, height=3.0, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN), mode=b3d.Mode.SUBTRACT)
        # Socket bore for Ø8mm CF mast
        with b3d.Locations((0.0, 0.0, -0.5)):
            b3d.Cylinder(radius=4.15, height=9.0, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN), mode=b3d.Mode.SUBTRACT)
        # Cable slot at rear (-X) rim
        with b3d.Locations((-16.5, 0.0, 12.2)):
            b3d.Box(6.0, 6.0, 5.0, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN), mode=b3d.Mode.SUBTRACT)
    return bp.part


def make_elrs_t_mount():
    """Horizontal rear ELRS T-antenna dipole holder (keeps dipole clean of carbon shielding)."""
    import build123d as b3d

    with b3d.BuildPart() as bp:
        # Center mounting block
        b3d.Box(18.0, 26.0, 5.0, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN))
        # Transverse dipole tube bar holding 2.4GHz / 915MHz T-antenna
        with b3d.Locations((-6.5, 0.0, 2.5)):
            b3d.Cylinder(radius=4.2, height=92.0, rotation=(90.0, 0.0, 0.0))
        # Inner dipole groove channel
        with b3d.Locations((-6.5, 0.0, 2.5)):
            b3d.Cylinder(radius=2.0, height=96.0, rotation=(90.0, 0.0, 0.0), mode=b3d.Mode.SUBTRACT)
        # 2x M3 mounting slots/holes
        for sy in (-8.5, 8.5):
            with b3d.Locations((4.0, sy, -0.5)):
                b3d.Cylinder(radius=1.65, height=7.0, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN), mode=b3d.Mode.SUBTRACT)
    return bp.part


def make_power_port_mount(p: FrameParams):
    """Rear XT60/XT90 connector bracket + Low-ESR electrolytic capacitor cradle."""
    import build123d as b3d

    is_90 = p.xt_type == "XT90"
    plug_w, plug_h = (21.5, 10.6) if is_90 else (16.2, 8.6)
    with b3d.BuildPart() as bp:
        b3d.Box(26.0, plug_w + 18.0, plug_h + 7.0, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN))
        # XT pocket cutout
        with b3d.Locations((-3.0, -4.5, 3.5)):
            b3d.Box(26.0, plug_w, plug_h, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN), mode=b3d.Mode.SUBTRACT)
        # Capacitor cylindrical cradle (Ø10.6 mm for 1000uF 35V Low-ESR)
        with b3d.Locations((0.0, plug_w / 2.0 + 3.0, plug_h * 0.5 + 3.5)):
            b3d.Cylinder(radius=5.3, height=30.0, rotation=(0.0, 90.0, 0.0), mode=b3d.Mode.SUBTRACT)
        # 2x bottom M3 ears
        for sy in (-plug_w / 2.0 - 5.0, plug_w / 2.0 + 5.0):
            with b3d.Locations((8.0, sy, -0.5)):
                b3d.Cylinder(radius=1.65, height=6.0, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN), mode=b3d.Mode.SUBTRACT)
    return bp.part


def make_skid_foot(p: FrameParams):
    """Watertight rounded shock-absorbing TPU runner foot receiving bottom of landing skid leg."""
    import build123d as b3d

    foot_len = max(136.0, p.battery_mm[0] * 1.04) if p.battery_mount == "bottom" else 148.0
    d = p.skid_foot_d_mm
    r_end = d * 0.48
    # Single clean extruded stadium pill with beveled edges (zero tangent sphere seams -> 100% watertight!)
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch(b3d.Plane.XY):
            b3d.SlotOverall(foot_len + d, d)
        b3d.extrude(amount=d)
        try:
            b3d.chamfer(bp.edges().filter_by(lambda e: e.center().Z < 0.2 or e.center().Z > d - 0.2), length=1.8)
        except Exception:
            pass
        # Top longitudinal slot (3.8 mm wide) receiving 3.5 mm skid plate
        with b3d.Locations((0.0, 0.0, d * 0.46)):
            b3d.Box(foot_len - 18.0, 3.8, d * 0.72, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN), mode=b3d.Mode.SUBTRACT)
    return bp.part


def make_skid_crossbar(p: FrameParams):
    """Transverse structural CF/PETG bridge under bottom_plate connecting skid_L & skid_R solidly (no floating skids!)."""
    import build123d as b3d

    span_y = 2.0 * (p.skid_y_mm + 7.0)
    bar_x = 14.0
    t = 5.0
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch(b3d.Plane.XY):
            b3d.RectangleRounded(bar_x, span_y, radius=3.5)
        b3d.extrude(amount=t)
        # Slots receiving skid_L & skid_R top tabs (3.8 mm wide)
        for side in (-1.0, 1.0):
            with b3d.Locations((0.0, side * p.skid_y_mm, -0.5)):
                b3d.Box(bar_x + 2.0, 3.8, 3.2, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN), mode=b3d.Mode.SUBTRACT)
        # M3 mounting holes matching bottom_plate at y = ±16 mm
        for sy in (-16.0, 16.0):
            with b3d.Locations((0.0, sy, -0.5)):
                b3d.Cylinder(radius=1.65, height=t + 2.0, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN), mode=b3d.Mode.SUBTRACT)
    return bp.part


# ---------------------------------------------------------------------------
# Reference Hardware Solids (for Assembly, Collision Audit & Studio Renders)
# ---------------------------------------------------------------------------

def make_reference_solids(p: FrameParams) -> dict[str, tuple[Any, str, tuple[float, float, float], float]]:
    """
    Returns dict: name -> (b3d_solid, category, rgb_color, alpha).
    Categories: 'hardware', 'reference'.
    """
    import build123d as b3d

    objs: dict[str, tuple[Any, str, tuple[float, float, float], float]] = {}

    # 1. Standoffs (AL_6061 knurled M3 posts)
    for idx, (sx, sy) in enumerate(p.standoff_xy):
        with b3d.BuildPart() as bp:
            with b3d.Locations((sx, sy, p.z_mid_top)):
                b3d.Cylinder(radius=2.5, height=p.standoff_h_mm, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN))
        objs[f"standoff_{idx}"] = (bp.part, "hardware", (0.72, 0.76, 0.82), 1.0)

    # 2. GPS Mast CF Rod (Ø8 mm)
    with b3d.BuildPart() as bp:
        with b3d.Locations((p.gps_x_mm, 0.0, p.z_top_top + 6.0)):
            b3d.Cylinder(radius=4.0, height=p.gps_mast_h_mm - 4.0, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN))
    objs["gps_mast_rod"] = (bp.part, "hardware", (0.16, 0.18, 0.21), 1.0)

    # 3. Battery block (exact LxWxH)
    bl, bw, bh = p.battery_mm
    bx, by, bz = p.battery_center_xyz
    with b3d.BuildPart() as bp:
        with b3d.Locations((bx, by, bz - bh / 2.0)):
            with b3d.BuildSketch(b3d.Plane.XY):
                b3d.RectangleRounded(bl, bw, radius=4.0)
            b3d.extrude(amount=bh)
    objs["ref_battery"] = (bp.part, "reference", (0.14, 0.36, 0.78), 1.0)

    # 4. Payload block (when payload_g > 0)
    if p.payload_g > 0:
        pl, pw, ph = p.payload_mm
        px, py, pz = p.payload_center_xyz
        with b3d.BuildPart() as bp:
            with b3d.Locations((px, py, pz - ph / 2.0)):
                with b3d.BuildSketch(b3d.Plane.XY):
                    b3d.RectangleRounded(pl, pw, radius=6.0)
                b3d.extrude(amount=ph)
        objs["ref_payload"] = (bp.part, "reference", (0.85, 0.45, 0.12), 0.95)

    # 5. Central dual electronics stack: 4-in-1 ESC / KARTAL_PDB + FC
    with b3d.BuildPart() as bp:
        with b3d.Locations((p.stack_x_mm, 0.0, p.z_mid_top + 4.5)):
            with b3d.BuildSketch(b3d.Plane.XY):
                b3d.RectangleRounded(42.0, 42.0, radius=3.0)
            b3d.extrude(amount=6.5)
    objs["ref_esc_pdb"] = (bp.part, "reference", (0.09, 0.48, 0.25), 1.0)

    with b3d.BuildPart() as bp:
        with b3d.Locations((p.stack_x_mm, 0.0, p.z_mid_top + 16.5)):
            with b3d.BuildSketch(b3d.Plane.XY):
                b3d.RectangleRounded(36.0, 36.0, radius=2.5)
            b3d.extrude(amount=6.0)
            # USB-C port cue on port side (+Y)
            with b3d.Locations((0.0, 17.5, 2.0)):
                b3d.Box(9.0, 4.0, 3.2, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN))
    objs["ref_fc"] = (bp.part, "reference", (0.15, 0.62, 0.36), 1.0)

    # 6. Rear VTX unit with heatsink
    with b3d.BuildPart() as bp:
        with b3d.Locations((p.vtx_x_mm, 0.0, p.z_mid_top + 4.0)):
            with b3d.BuildSketch(b3d.Plane.XY):
                b3d.RectangleRounded(30.5, 30.5, radius=2.5)
            b3d.extrude(amount=11.0)
    objs["ref_vtx"] = (bp.part, "reference", (0.58, 0.58, 0.64), 1.0)

    # 7. Front 19x19mm FPV/EO Camera + protruding lens barrel
    with b3d.BuildPart() as bp:
        with b3d.Locations((p.cam_x_mm + 2.0, 0.0, p.cam_z_mm)):
            b3d.Box(19.0, 19.0, 19.0, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.CENTER))
            with b3d.Locations((12.5, 0.0, 0.0)):
                b3d.Cylinder(radius=7.0, height=10.0, rotation=(0.0, 90.0, 0.0))
    objs["ref_camera"] = (bp.part, "reference", (0.12, 0.12, 0.14), 1.0)

    # 8. GPS/Compass Puck atop mast
    with b3d.BuildPart() as bp:
        with b3d.Locations((p.gps_x_mm, 0.0, p.z_top_top + p.gps_mast_h_mm + 13.0)):
            b3d.Cylinder(radius=15.0, height=10.0, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN))
    objs["ref_gps"] = (bp.part, "reference", (0.90, 0.90, 0.92), 1.0)

    # 9. Capacitor (1000uF 35V) & XT60/XT90 plug
    with b3d.BuildPart() as bp:
        with b3d.Locations((-28.0, 18.0, p.z_mid_top + 11.0)):
            b3d.Cylinder(radius=5.0, height=18.0, rotation=(0.0, 90.0, 0.0))
    objs["ref_capacitor"] = (bp.part, "reference", (0.10, 0.25, 0.55), 1.0)

    with b3d.BuildPart() as bp:
        with b3d.Locations((-p.x_rear_mm + 12.0, -14.0, p.z_mid_top + 10.0)):
            b3d.Box(20.0, 16.0, 8.5, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.CENTER))
    objs["ref_xt_plug"] = (bp.part, "reference", (0.95, 0.78, 0.08), 1.0)

    # 10. Motors, ESC cooling heatsinks & translucent Prop Disks
    for idx, ((mx, my), (ax, ay), ang) in enumerate(zip(p.motor_positions_xy, p.arm_anchors_xy, p.arm_angles_deg)):
        # Motor stator + bell + shaft
        with b3d.BuildPart() as bp:
            with b3d.Locations((mx, my, p.z_arm_top)):
                b3d.Cylinder(radius=p.motor_od_mm / 2.0, height=p.motor_h_mm, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN))
            with b3d.Locations((mx, my, p.z_arm_top + p.motor_h_mm)):
                b3d.Cylinder(radius=5.0, height=8.0, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN))
        objs[f"ref_motor_{idx}"] = (bp.part, "reference", (0.28, 0.30, 0.34), 1.0)

        # Individual arm ESC block inside cooling tray
        esc_x = max(54.0, min(p.arm_length_mm - p.arm_tip_r_mm - 22.0, 0.62 * p.arm_length_mm))
        if p.arm_length_mm - p.arm_tip_r_mm - 32.0 > 42.0:
            ex, ey = _transform_local_to_global(esc_x, 0.0, (ax, ay), ang)
            with b3d.BuildPart() as bp:
                with b3d.Locations((0.0, 0.0, 0.0)):
                    b3d.Box(24.0, max(11.0, p.arm_mid_width_mm - 6.0), 6.0, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.MIN))
            esc_solid = bp.part.rotate(b3d.Axis.Z, ang).move(b3d.Location((ex, ey, p.z_arm_top + 2.0)))
            objs[f"ref_esc_arm_{idx}"] = (esc_solid, "reference", (0.16, 0.45, 0.72), 1.0)

        # Translucent prop disk + 2-blade prop silhouette
        with b3d.BuildPart() as bp:
            with b3d.Locations((mx, my, p.prop_z_mm)):
                b3d.Cylinder(radius=p.prop_mm / 2.0, height=1.2, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.CENTER))
        objs[f"ref_prop_{idx}"] = (bp.part, "reference", (0.15, 0.68, 0.90), 0.16)

        with b3d.BuildPart() as bp:
            b3d.Cylinder(radius=6.5, height=4.5, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.CENTER))
            b3d.Box(p.prop_mm - 4.0, max(14.0, p.prop_mm * 0.08), 1.8, align=(b3d.Align.CENTER, b3d.Align.CENTER, b3d.Align.CENTER))
        blade_ang = ang + (25.0 if idx % 2 == 0 else -25.0)
        objs[f"ref_blade_{idx}"] = (
            bp.part.rotate(b3d.Axis.Z, blade_ang).move(b3d.Location((mx, my, p.prop_z_mm))),
            "reference",
            (0.08, 0.11, 0.15),
            0.78,
        )

    return objs


# ---------------------------------------------------------------------------
# True 3D Clearance & Collision Audit
# ---------------------------------------------------------------------------

def run_clearance_audit(p: FrameParams) -> dict[str, Any]:
    prop_r = p.prop_mm / 2.0

    # 1. Prop-to-prop minimum tip clearance
    min_p2p = 1e9
    for i in range(p.n_motors):
        for j in range(i + 1, p.n_motors):
            d = math.hypot(
                p.motor_positions_xy[i][0] - p.motor_positions_xy[j][0],
                p.motor_positions_xy[i][1] - p.motor_positions_xy[j][1],
            ) - p.prop_mm
            min_p2p = min(min_p2p, d)

    # 2. Prop-to-plate horizontal clearance (min across bottom, mid, top plates!)
    min_p2plate_h = 1e9
    for mx, my in p.motor_positions_xy:
        for poly in (p.bottom_outer_pts, p.mid_outer_pts, p.top_outer_pts):
            # Sample boundary segments densely
            for px, py in poly:
                d = math.hypot(mx - px, my - py) - prop_r
                min_p2plate_h = min(min_p2plate_h, d)
            n = len(poly)
            for k in range(n):
                x1, y1 = poly[k]
                x2, y2 = poly[(k + 1) % n]
                d = dist_point_to_segment(mx, my, x1, y1, x2, y2) - prop_r
                min_p2plate_h = min(min_p2plate_h, d)

    # Vertical clearance from prop disk bottom to motor arm top / ESC mount top
    prop_to_arm_vert = p.prop_z_mm - (p.z_arm_top + 8.0)

    # 3. Prop-to-camera-cage horizontal clearance
    cam_corners = [
        (p.cam_x_mm - 16.0, -p.cam_inner_w_mm / 2.0 - 2.5),
        (p.cam_x_mm - 16.0, +p.cam_inner_w_mm / 2.0 + 2.5),
        (p.cam_x_mm + 21.0, -p.cam_inner_w_mm / 2.0 - 2.5),
        (p.cam_x_mm + 21.0, +p.cam_inner_w_mm / 2.0 + 2.5),
    ]
    min_p2cam = min(math.hypot(mx - cx, my - cy) - prop_r for mx, my in p.motor_positions_xy for cx, cy in cam_corners)

    # 4. Prop-to-GPS-puck 3D clearance
    gps_puck_bot = p.z_top_top + p.gps_mast_h_mm
    min_p2gps_h = min(math.hypot(mx - p.gps_x_mm, my) - prop_r - 18.0 for mx, my in p.motor_positions_xy)
    p2gps_3d = min(
        math.hypot(max(0.0, math.hypot(mx - p.gps_x_mm, my) - prop_r - 18.0), max(0.0, gps_puck_bot - p.prop_z_mm))
        for mx, my in p.motor_positions_xy
    )
    if p2gps_3d < 0.1 and gps_puck_bot < p.prop_z_mm:
        p2gps_3d = min_p2gps_h

    # 5. Prop-to-battery clearance (3D aware!)
    bl, bw, bh = p.battery_mm
    bx, by, bz = p.battery_center_xyz
    bat_z_min, bat_z_max = bz - bh / 2.0, bz + bh / 2.0
    bat_corners = [
        (bx - bl / 2.0, by - bw / 2.0),
        (bx + bl / 2.0, by - bw / 2.0),
        (bx + bl / 2.0, by + bw / 2.0),
        (bx - bl / 2.0, by + bw / 2.0),
    ]
    min_p2bat_h = min(math.hypot(mx - cx, my - cy) - prop_r for mx, my in p.motor_positions_xy for cx, cy in bat_corners)
    bat_vert_gap = max(0.0, p.prop_z_mm - bat_z_max, bat_z_min - p.prop_z_mm)
    min_p2bat_3d = max(min_p2bat_h, bat_vert_gap) if min_p2bat_h < 0 else math.hypot(min_p2bat_h, bat_vert_gap)

    # 6. Ground clearance (below battery tray / payload / camera lens)
    if p.battery_mount == "bottom" and p.payload_g > 0:
        lowest_z = p.payload_center_xyz[2] - p.payload_mm[2] / 2.0
    elif p.battery_mount == "bottom":
        lowest_z = bat_z_min - 2.6  # bottom of battery_tray
    elif p.payload_g > 0:
        lowest_z = p.payload_center_xyz[2] - p.payload_mm[2] / 2.0
    else:
        lowest_z = 0.0
    belly_ground = lowest_z - p.z_ground_mm
    cam_ground = (p.cam_z_mm - 10.0) - p.z_ground_mm

    # 7. Skid inner clearance to battery / payload
    belly_hw = max(bw / 2.0 if p.battery_mount == "bottom" else 0.0, p.payload_mm[1] / 2.0 if p.payload_g > 0 else 0.0)
    skid_side_gap = (p.skid_y_mm - 1.75) - belly_hw

    # 8. Internal avionics stack headroom (FC top at z_mid_top+22.5 vs z_top_bot)
    stack_headroom = p.z_top_bot - (p.z_mid_top + 22.5)

    # 9. Camera horizontal FOV check (±30° cone from lens front)
    lens_x = p.cam_x_mm + 14.0
    fov_clear = True
    min_fov_margin_deg = 90.0
    for mx, my in p.motor_positions_xy:
        dx = mx - lens_x
        if dx > 5.0:
            dy = abs(my)
            ang = math.degrees(math.atan2(dy, dx))
            half_prop_ang = math.degrees(math.asin(min(0.99, prop_r / max(prop_r + 1.0, math.hypot(dx, dy)))))
            margin = (ang - half_prop_ang) - 25.0
            min_fov_margin_deg = min(min_fov_margin_deg, margin)
            if margin < 0:
                fov_clear = False

    # Effective prop-to-plate clearance (minimum horizontal clear distance to all body plates)
    all_ok = (
        min_p2p >= GATE_PROP_TO_PROP_MM
        and min_p2plate_h >= GATE_PROP_TO_PLATE_MM
        and belly_ground >= GATE_BELLY_GROUND_MM
        and prop_to_arm_vert >= 10.0
        and stack_headroom >= 4.0
        and skid_side_gap >= 6.0
        and (min_p2gps_h >= 12.0 or gps_puck_bot >= p.prop_z_mm + 12.0)
    )

    return {
        "prop_to_prop_mm": round(min_p2p, 2),
        "prop_to_plate_mm": round(min_p2plate_h, 2),
        "prop_to_plate_horiz_mm": round(min_p2plate_h, 2),
        "prop_to_arm_esc_vert_mm": round(prop_to_arm_vert, 2),
        "prop_to_camera_cage_mm": round(min_p2cam, 2),
        "prop_to_gps_mm": round(max(min_p2gps_h, p2gps_3d), 2),
        "prop_to_battery_mm": round(min_p2bat_3d, 2),
        "belly_ground_mm": round(belly_ground, 2),
        "camera_ground_mm": round(cam_ground, 2),
        "battery_skid_side_mm": round(skid_side_gap, 2),
        "stack_internal_headroom_mm": round(stack_headroom, 2),
        "camera_fov_clear": fov_clear,
        "camera_fov_margin_deg": round(min_fov_margin_deg, 1),
        "all_ok": bool(all_ok),
    }


# ---------------------------------------------------------------------------
# Real gmsh 3D Tetrahedral Mesh on arm_0.step
# ---------------------------------------------------------------------------

def run_gmsh_arm_mesh(arm_step: Path, out_msh: Path) -> dict[str, Any]:
    import gmsh

    gmsh.initialize()
    try:
        gmsh.option.setNumber("General.Terminal", 0)
        gmsh.model.add("arm_0")
        gmsh.model.occ.importShapes(str(arm_step))
        gmsh.model.occ.synchronize()
        gmsh.option.setNumber("Mesh.CharacteristicLengthMin", 2.0)
        gmsh.option.setNumber("Mesh.CharacteristicLengthMax", 5.5)
        gmsh.option.setNumber("Mesh.Algorithm3D", 1)  # Delaunay
        gmsh.option.setNumber("Mesh.Optimize", 1)
        gmsh.model.mesh.generate(3)

        node_tags, _, _ = gmsh.model.mesh.getNodes()
        etypes, etags, _ = gmsh.model.mesh.getElements()
        n_tri = 0
        n_tet = 0
        tet_tags = []
        for et, tags in zip(etypes, etags):
            if et == 2:
                n_tri += len(tags)
            elif et == 4:
                n_tet += len(tags)
                tet_tags = tags

        min_sicn = None
        mean_sicn = None
        if len(tet_tags) > 0:
            quals = gmsh.model.mesh.getElementQualities(tet_tags, "minSICN")
            min_sicn = round(float(np.min(quals)), 4)
            mean_sicn = round(float(np.mean(quals)), 4)

        gmsh.write(str(out_msh))
        return {
            "tag": "[GERCEK COZUCU - GMSH 3B MESH]",
            "file": out_msh.name,
            "nodes": int(len(node_tags)),
            "triangles": int(n_tri),
            "tetrahedra": int(n_tet),
            "min_sicn": min_sicn,
            "mean_sicn": mean_sicn,
            "status": "OK" if n_tet > 0 and out_msh.exists() and out_msh.stat().st_size > 0 else "FAIL",
        }
    finally:
        gmsh.finalize()


# ---------------------------------------------------------------------------
# Studio-Shaded matplotlib Renders (4view.png + internal_stack_cutaway.png)
# ---------------------------------------------------------------------------

def _plot_mesh_shaded(ax, mesh, color_rgb, alpha=1.0, edge_alpha=0.0, light_dir=None):
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection

    if mesh is None or len(mesh.faces) == 0:
        return
    # Decimate lightly only for huge curved visual meshes if needed
    verts = mesh.vertices
    faces = mesh.faces
    tris = verts[faces]
    normals = mesh.face_normals
    if light_dir is None:
        light_dir = np.array([0.45, -0.55, 0.70])
    light_dir = light_dir / np.linalg.norm(light_dir)
    diff = np.clip(normals @ light_dir, -0.2, 1.0)
    shade = np.clip(0.42 + 0.58 * (0.5 + 0.5 * diff), 0.25, 1.0)
    base = np.array(color_rgb, dtype=float)
    face_colors = np.zeros((len(faces), 4), dtype=float)
    face_colors[:, :3] = np.clip(base[None, :] * shade[:, None], 0.0, 1.0)
    face_colors[:, 3] = alpha
    ec = (0.05, 0.08, 0.12, edge_alpha) if edge_alpha > 0 else "none"
    coll = Poly3DCollection(tris, facecolors=face_colors, edgecolor=ec, linewidths=0.15 if edge_alpha > 0 else 0.0, shade=False)
    ax.add_collection3d(coll)


def _set_equal_3d(ax, bounds_min, bounds_max, pad_frac=0.08):
    center = 0.5 * (bounds_min + bounds_max)
    span = float(np.max(bounds_max - bounds_min)) * (1.0 + pad_frac)
    half = max(span / 2.0, 10.0)
    ax.set_xlim(center[0] - half, center[0] + half)
    ax.set_ylim(center[1] - half, center[1] + half)
    ax.set_zlim(center[2] - half, center[2] + half)
    try:
        ax.set_box_aspect((1.0, 1.0, 1.0))
    except Exception:
        pass


def render_4view(
    p: FrameParams,
    clearances: dict[str, Any],
    cg_mm: tuple[float, float, float],
    scene_items: list[tuple[str, Any, tuple[float, float, float], float]],
    out_png: Path,
) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Patch

    # Compute overall bounds
    all_mins, all_maxs = [], []
    for _, mesh, _, _ in scene_items:
        if mesh is not None and len(mesh.vertices) > 0:
            all_mins.append(mesh.bounds[0])
            all_maxs.append(mesh.bounds[1])
    bmin = np.min(np.vstack(all_mins), axis=0)
    bmax = np.max(np.vstack(all_maxs), axis=0)

    fig = plt.figure(figsize=(15.5, 11.5), facecolor="#0d131d")
    fig.suptitle(
        f"{p.name} | {p.n_motors}-Motor {p.layout.upper()} ({p.prop_in:.1f}\" Prop) | WB={p.wheelbase_mm:.0f} mm | "
        f"Prop-Prop={clearances['prop_to_prop_mm']:.1f} mm | Prop-Plate={clearances['prop_to_plate_mm']:.1f} mm | "
        f"Belly-Ground={clearances['belly_ground_mm']:.1f} mm",
        color="#f0f4f8",
        fontsize=12.5,
        fontweight="bold",
        y=0.975,
    )

    views = [
        (221, "ISOMETRIC 3D STUDIO", 27, -52, "persp"),
        (222, "TOP PLAN (+X Forward, Prop Clearances)", 90, -90, "ortho"),
        (223, "SIDE ELEVATION (+X Right, Ground & GPS Mast)", 0, -90, "ortho"),
        (224, "FRONT ELEVATION (Camera, Skids & Belly Clearance)", 0, 0, "ortho"),
    ]

    for pos, title, elev, azim, proj in views:
        ax = fig.add_subplot(pos, projection="3d", facecolor="#121b28")
        ax.set_proj_type(proj)
        # Render opaque first, translucent prop disks last
        for name, mesh, col, alpha in sorted(scene_items, key=lambda item: (0 if item[3] >= 0.99 else 1)):
            _plot_mesh_shaded(ax, mesh, col, alpha=alpha, edge_alpha=0.05 if "prop" in name else 0.0)

        # Ground plane grid reference on side/front/iso
        if pos in (221, 223, 224):
            gx = np.linspace(bmin[0] * 0.9, bmax[0] * 0.9, 2)
            gy = np.linspace(bmin[1] * 0.9, bmax[1] * 0.9, 2)
            GX, GY = np.meshgrid(gx, gy)
            GZ = np.full_like(GX, p.z_ground_mm)
            ax.plot_wireframe(GX, GY, GZ, color="#3b4d63", linewidth=0.9, alpha=0.55)

        # CG marker
        ax.scatter([cg_mm[0]], [cg_mm[1]], [cg_mm[2]], color="#ff4757", s=48, zorder=20, marker="x", linewidths=2.0)

        # Tight balanced framing + hide collapsed depth axis labels on ortho views!
        span_xy = max(float(bmax[0] - bmin[0]), float(bmax[1] - bmin[1])) * 1.06
        span_z = float(bmax[2] - bmin[2]) * 1.25
        cx, cy, cz = 0.5 * (bmin + bmax)
        if pos == 221:
            _set_equal_3d(ax, bmin, bmax, pad_frac=0.04)
            ax.set_xlabel("X [mm]", color="#8fa5bf", fontsize=8, labelpad=2)
            ax.set_ylabel("Y [mm]", color="#8fa5bf", fontsize=8, labelpad=2)
            ax.set_zlabel("Z [mm]", color="#8fa5bf", fontsize=8, labelpad=2)
        elif pos == 222:
            ax.set_xlim(cx - span_xy / 2.0, cx + span_xy / 2.0)
            ax.set_ylim(cy - span_xy / 2.0, cy + span_xy / 2.0)
            ax.set_zlim(cz - span_z / 2.0, cz + span_z / 2.0)
            ax.set_box_aspect((1.0, 1.0, 0.35))
            ax.set_xlabel("X [mm]", color="#8fa5bf", fontsize=8, labelpad=2)
            ax.set_ylabel("Y [mm]", color="#8fa5bf", fontsize=8, labelpad=2)
            ax.set_zticks([])
            ax.set_zlabel("")
        elif pos == 223:
            ax.set_xlim(cx - span_xy / 2.0, cx + span_xy / 2.0)
            ax.set_ylim(cy - span_xy / 2.0, cy + span_xy / 2.0)
            ax.set_zlim(bmin[2] - 25.0, bmax[2] + 35.0)
            ax.set_box_aspect((1.0, 0.35, 0.65))
            ax.set_xlabel("X [mm] (Forward +)", color="#8fa5bf", fontsize=8, labelpad=2)
            ax.set_zlabel("Z [mm]", color="#8fa5bf", fontsize=8, labelpad=2)
            ax.set_yticks([])
            ax.set_ylabel("")
        else:
            ax.set_xlim(cx - span_xy / 2.0, cx + span_xy / 2.0)
            ax.set_ylim(cy - span_xy / 2.0, cy + span_xy / 2.0)
            ax.set_zlim(bmin[2] - 25.0, bmax[2] + 35.0)
            ax.set_box_aspect((0.35, 1.0, 0.65))
            ax.set_ylabel("Y [mm] (Left +)", color="#8fa5bf", fontsize=8, labelpad=2)
            ax.set_zlabel("Z [mm]", color="#8fa5bf", fontsize=8, labelpad=2)
            ax.set_xticks([])
            ax.set_xlabel("")
        ax.view_init(elev=elev, azim=azim)
        ax.set_title(title, color="#cde0f5", fontsize=10.5, pad=6, fontweight="bold")
        ax.tick_params(colors="#7c93ad", labelsize=7.5)
        for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
            axis.pane.fill = False
            axis.pane.set_edgecolor("#223044")
            axis._axinfo["grid"]["color"] = "#1f2c3f"

    legend_handles = [
        Patch(facecolor="#2c343f", edgecolor="#8da2b8", label="CF 3K Plates & Truss Arms"),
        Patch(facecolor="#d97a26", label="PETG Mounts (ESC/Battery/GPS/ELRS)"),
        Patch(facecolor="#245cc7", label=f"Battery ({p.battery_mm[0]:.0f}x{p.battery_mm[1]:.0f}x{p.battery_mm[2]:.0f} mm)"),
        Patch(facecolor="#1d9e5c", label="FC + 4-in-1 ESC / PDB Stack"),
        Patch(facecolor="#26ade6", alpha=0.35, label=f"Prop Sweep ({p.prop_mm:.0f} mm)"),
        Patch(facecolor="#ff4757", label=f"CG ({cg_mm[0]:.1f}, {cg_mm[1]:.1f}, {cg_mm[2]:.1f}) mm"),
    ]
    fig.legend(
        handles=legend_handles,
        loc="lower center",
        ncol=6,
        frameon=True,
        facecolor="#162130",
        edgecolor="#2d4057",
        labelcolor="#e4edf7",
        fontsize=8.2,
        bbox_to_anchor=(0.5, 0.012),
    )
    plt.tight_layout(rect=[0.0, 0.045, 1.0, 0.945])
    fig.savefig(str(out_png), dpi=165, facecolor="#0d131d")
    plt.close(fig)


def render_internal_stack_cutaway(
    p: FrameParams,
    arm_spec: Plate2DSpec,
    clearances: dict[str, Any],
    gmsh_info: dict[str, Any],
    scene_items: list[tuple[str, Any, tuple[float, float, float], float]],
    out_png: Path,
) -> None:
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import Circle, Polygon as MplPoly, Rectangle

    fig = plt.figure(figsize=(16.5, 11.8), facecolor="#0d131d")
    fig.suptitle(
        f"{p.name} — INTERNAL ELECTRONICS STACK CUTAWAY & ARM DETAIL | "
        f"[GERCEK 3B GEOMETRI] | gmsh arm_0: {gmsh_info.get('nodes', 0)} nodes / {gmsh_info.get('tetrahedra', 0)} tets",
        color="#f0f4f8",
        fontsize=12.5,
        fontweight="bold",
        y=0.978,
    )

    # ---- Panel 1 (Top-Left): True X-Z Centerline Cross-Section Cutaway ----
    ax1 = fig.add_subplot(221, facecolor="#121b28")
    ax1.set_title("1. SIDE CENTERLINE CUTAWAY (X-Z, Real Internal Bays)", color="#cde0f5", fontsize=10.5, fontweight="bold")

    # Ground line
    ax1.axhline(p.z_ground_mm, color="#6c7f96", linewidth=2.0, linestyle="--")
    ax1.text(-p.x_rear_mm - 20, p.z_ground_mm - 5.0, "GROUND PLANE", color="#8da2b8", fontsize=7.5, va="top")

    # Structural plates (bottom, mid, top)
    ax1.add_patch(Rectangle((-p.x_rear_mm, 0.0), p.x_front_mm + p.x_rear_mm, p.plate_thick_mm, fc="#3c4856", ec="#a8bacf", lw=0.9, hatch="///", label="CF Structural Plates"))
    ax1.add_patch(Rectangle((-p.x_rear_mm + 1.5, p.z_mid_bot), p.x_front_mm + p.x_rear_mm - 3.0, p.mid_thick_mm, fc="#3c4856", ec="#a8bacf", lw=0.9, hatch="///"))
    ax1.add_patch(Rectangle((-p.x_rear_mm, p.z_top_bot), p.x_front_mm + p.x_rear_mm + 12.0, p.top_thick_mm, fc="#3c4856", ec="#a8bacf", lw=0.9, hatch="///"))
    # Sandwiched arm cross-section hint
    ax1.add_patch(Rectangle((-38.0, p.z_arm_bot), 76.0, p.arm_thick_mm, fc="#55667a", ec="#c7d5e5", lw=0.8, alpha=0.85, label="Sandwiched CF Arm Root"))

    # Standoffs (background line silhouettes)
    for sx, sy in p.standoff_xy:
        if sy > 0:
            ax1.add_patch(Rectangle((sx - 2.5, p.z_mid_top), 5.0, p.standoff_h_mm, fc="#9aa9ba", ec="#d3dde8", lw=0.5, alpha=0.72))

    # Central dual electronics stack (4-in-1 ESC / PDB + FC + grommets)
    ax1.add_patch(Rectangle((p.stack_x_mm - 21.0, p.z_mid_top + 4.5), 42.0, 6.5, fc="#198754", ec="#7be0ae", lw=1.0))
    ax1.text(p.stack_x_mm, p.z_mid_top + 7.7, "ESC / PDB\n30.5/20", color="white", fontsize=6.5, ha="center", va="center", fontweight="bold")
    ax1.add_patch(Rectangle((p.stack_x_mm - 18.0, p.z_mid_top + 16.5), 36.0, 6.0, fc="#25a96b", ec="#a6f2cd", lw=1.0))
    ax1.text(p.stack_x_mm, p.z_mid_top + 19.5, "FC STACK", color="white", fontsize=6.8, ha="center", va="center", fontweight="bold")

    # Rear VTX bay + SMA bulkhead
    ax1.add_patch(Rectangle((p.vtx_x_mm - 15.25, p.z_mid_top + 4.0), 30.5, 11.0, fc="#8a96a8", ec="#eef4fa", lw=0.9))
    ax1.text(p.vtx_x_mm, p.z_mid_top + 9.5, "VTX\n25.5/20", color="#101722", fontsize=6.5, ha="center", va="center", fontweight="bold")
    ax1.add_patch(Rectangle((-p.x_rear_mm + 6.0, p.z_mid_top), 2.8, p.standoff_h_mm, fc="#d97a26", ec="#ffd2a6", lw=0.8))
    ax1.text(-p.x_rear_mm + 2.0, p.z_mid_top + p.standoff_h_mm * 0.55, "SMA /\nELRS", color="#ffbe80", fontsize=6.5, ha="right", va="center")

    # Front 19x19mm camera + lens + protective top visor callout
    ax1.add_patch(Rectangle((p.cam_x_mm - 7.5, p.cam_z_mm - 9.5), 19.0, 19.0, fc="#1e242c", ec="#86c5ff", lw=1.1))
    ax1.add_patch(Rectangle((p.cam_x_mm + 11.5, p.cam_z_mm - 7.0), 10.0, 14.0, fc="#2b3746", ec="#86c5ff", lw=1.0))
    ax1.text(p.cam_x_mm + 2.0, p.cam_z_mm, "19x19\nCAM", color="#e6f2ff", fontsize=6.4, ha="center", va="center", fontweight="bold")
    ax1.annotate("Top Visor", xy=(p.x_front_mm + 10, p.z_top_top + 1.0), xytext=(p.x_front_mm - 5, p.z_top_top + 22),
                 color="#70d6ff", fontsize=7.5, arrowprops=dict(arrowstyle="->", color="#70d6ff", lw=0.9))

    # GPS Mast + Puck
    ax1.add_patch(Rectangle((p.gps_x_mm - 11.5, p.z_top_top), 23.0, 3.2, fc="#d97a26", ec="#ffd2a6", lw=0.7))
    ax1.add_patch(Rectangle((p.gps_x_mm - 4.0, p.z_top_top + 3.2), 8.0, p.gps_mast_h_mm + 6.8, fc="#2f3a47", ec="#9db2c7", lw=0.8))
    ax1.add_patch(Rectangle((p.gps_x_mm - 15.0, p.z_top_top + p.gps_mast_h_mm + 13.0), 30.0, 10.0, fc="#dfe6ee", ec="#4f637a", lw=1.0))
    ax1.text(p.gps_x_mm, p.z_top_top + p.gps_mast_h_mm + 18.0, "GPS", color="#101824", fontsize=6.8, ha="center", va="center", fontweight="bold")

    # Battery + Payload + Landing Skid projection
    bl, bw, bh = p.battery_mm
    bx, by, bz = p.battery_center_xyz
    ax1.add_patch(Rectangle((bx - bl / 2.0, bz - bh / 2.0), bl, bh, fc="#245cc7", ec="#89b4ff", lw=1.1, alpha=0.92))
    ax1.text(bx, bz, f"BATTERY\n{bl:.0f}x{bw:.0f}x{bh:.0f}", color="white", fontsize=7.0, ha="center", va="center", fontweight="bold")
    if p.payload_g > 0:
        pl, pw, ph = p.payload_mm
        px, py, pz = p.payload_center_xyz
        ax1.add_patch(Rectangle((px - pl / 2.0, pz - ph / 2.0), pl, ph, fc="#d97706", ec="#fde68a", lw=1.1, alpha=0.92))
        ax1.text(px, pz, f"PAYLOAD\n{p.payload_g:.0f} g", color="white", fontsize=7.0, ha="center", va="center", fontweight="bold")

    # Skid outline projected lightly behind battery
    skid_l = max(136.0, bl * 1.04) if p.battery_mount == "bottom" else 148.0
    ax1.add_patch(Rectangle((-skid_l / 2.0, p.z_ground_mm), skid_l, p.skid_foot_d_mm, fc="#4b5563", ec="#9ca3af", lw=0.8, alpha=0.55))
    ax1.plot([-34.0, -skid_l / 2.0 + 12.0], [0.0, p.z_ground_mm + p.skid_foot_d_mm], color="#9ca3af", lw=1.8, alpha=0.65)
    ax1.plot([34.0, skid_l / 2.0 - 12.0], [0.0, p.z_ground_mm + p.skid_foot_d_mm], color="#9ca3af", lw=1.8, alpha=0.65)

    # Prop Z plane indicator (placed cleanly left of stack, avoiding headroom label!)
    ax1.axhline(p.prop_z_mm, color="#26ade6", linewidth=1.2, linestyle=":")
    ax1.text(-p.x_rear_mm + 26, p.prop_z_mm + 3.2, f"PROP PLANE Z={p.prop_z_mm:.1f} mm", color="#58c7f3", fontsize=7.0, ha="left")

    # Belly ground clearance callout arrow
    low_z = p.z_ground_mm + clearances["belly_ground_mm"]
    ax1.annotate("", xy=(bx + bl * 0.56, p.z_ground_mm), xytext=(bx + bl * 0.56, low_z),
                 arrowprops=dict(arrowstyle="<->", color="#4ade80", lw=1.4))
    ax1.text(bx + bl * 0.58, 0.5 * (p.z_ground_mm + low_z), f"{clearances['belly_ground_mm']:.1f} mm\nclear", color="#4ade80", fontsize=7.2, va="center")

    # Headroom callout (cleanly positioned inside bay right of FC)
    ax1.annotate("", xy=(p.stack_x_mm + 26, p.z_mid_top + 22.5), xytext=(p.stack_x_mm + 26, p.z_top_bot),
                 arrowprops=dict(arrowstyle="<->", color="#fbbf24", lw=1.2))
    ax1.text(p.stack_x_mm + 29, p.z_mid_top + 29.0, f"{clearances['stack_internal_headroom_mm']:.1f} mm\nheadroom", color="#fbbf24", fontsize=6.6, va="center")

    ax1.set_xlim(-p.x_rear_mm - 32, p.x_front_mm + 44)
    ax1.set_ylim(p.z_ground_mm - 18, max(p.z_top_top + p.gps_mast_h_mm + 34, bz + bh / 2.0 + 24))
    ax1.set_aspect("equal", adjustable="box")
    ax1.grid(True, color="#223044", alpha=0.55, lw=0.6)
    ax1.tick_params(colors="#7c93ad", labelsize=8)
    ax1.set_xlabel("X [mm] (Forward +)", color="#9cb2ca", fontsize=8.5)
    ax1.set_ylabel("Z [mm] (Up +)", color="#9cb2ca", fontsize=8.5)

    # ---- Panel 2 (Top-Right): 3D Open-Bay Cutaway (top_plate & cam_plate_R hidden!) ----
    ax2 = fig.add_subplot(222, projection="3d", facecolor="#121b28")
    ax2.set_title("2. 3D OPEN-BAY CUTAWAY (Top Plate & Right Cam Guard Removed)", color="#cde0f5", fontsize=10.5, fontweight="bold")
    cut_mins, cut_maxs = [], []
    for name, mesh, col, alpha in scene_items:
        if name in ("top_plate", "cam_plate_R", "ref_prop_0", "ref_prop_1", "ref_prop_2", "ref_prop_3",
                    "ref_prop_4", "ref_prop_5", "ref_prop_6", "ref_prop_7"):
            continue
        if "blade" in name:
            continue
        # Hide top-mounted battery & tray in open-bay view so internal FC/ESC/VTX stack is clearly visible!
        if p.battery_mount == "top" and name in ("ref_battery", "battery_tray"):
            continue
        if name.startswith("arm_") or "motor" in name or "esc_arm" in name or "esc_cooling" in name:
            alpha = 0.90
        _plot_mesh_shaded(ax2, mesh, col, alpha=alpha)
        if name in ("bottom_plate", "ref_gps", "ref_battery", "ref_payload", "skid_foot_L", "cam_plate_L"):
            cut_mins.append(mesh.bounds[0])
            cut_maxs.append(mesh.bounds[1])
    cbmin = np.min(np.vstack(cut_mins), axis=0) - np.array([22.0, 42.0, 12.0])
    cbmax = np.max(np.vstack(cut_maxs), axis=0) + np.array([22.0, 42.0, 18.0])
    _set_equal_3d(ax2, cbmin, cbmax, pad_frac=0.04)
    ax2.view_init(elev=30, azim=-48)
    ax2.tick_params(colors="#7c93ad", labelsize=7.5)
    ax2.set_xlabel("X [mm]", color="#8fa5bf", fontsize=8)
    ax2.set_ylabel("Y [mm]", color="#8fa5bf", fontsize=8)
    ax2.set_zlabel("Z [mm]", color="#8fa5bf", fontsize=8)
    for axis in (ax2.xaxis, ax2.yaxis, ax2.zaxis):
        axis.pane.fill = False
        axis.pane.set_edgecolor("#223044")
        axis._axinfo["grid"]["color"] = "#1f2c3f"

    # ---- Panel 3 (Bottom-Left): Top X-Ray Plan + Prop Clearance & Camera FOV ----
    ax3 = fig.add_subplot(223, facecolor="#121b28")
    ax3.set_title("3. TOP X-RAY PLAN (Prop Sweep, Clearances & Camera FOV)", color="#cde0f5", fontsize=10.5, fontweight="bold")
    # Draw arms
    for (ax_r, ay_r), ang in zip(p.arm_anchors_xy, p.arm_angles_deg):
        ca, sa = math.cos(math.radians(ang)), math.sin(math.radians(ang))
        pts_g = [(ax_r + x * ca - y * sa, ay_r + x * sa + y * ca) for x, y in arm_spec.outer]
        ax3.add_patch(MplPoly(pts_g, closed=True, fc="#3b4858", ec="#8ea3ba", lw=0.9, alpha=0.88))
        for cut in arm_spec.cutouts:
            cg_pts = [(ax_r + x * ca - y * sa, ay_r + x * sa + y * ca) for x, y in cut]
            ax3.add_patch(MplPoly(cg_pts, closed=True, fc="#121b28", ec="#647991", lw=0.5))
    # Draw plates & battery/payload footprints
    ax3.add_patch(MplPoly(p.bottom_outer_pts, closed=True, fc="#2b3746", ec="#cbd8e6", lw=1.1, alpha=0.72))
    ax3.add_patch(Rectangle((bx - bl / 2.0, by - bw / 2.0), bl, bw, fc="#245cc7", ec="#8cb8ff", lw=1.0, alpha=0.35, linestyle="--", label="Battery Footprint"))
    # Stack dual patterns
    for half, col_s in ((15.25, "#34d399"), (10.0, "#fde047")):
        for sx in (-half, half):
            for sy in (-half, half):
                ax3.add_patch(Circle((p.stack_x_mm + sx, sy), 1.8, fc=col_s, ec="none"))
    # VTX bay + GPS puck
    ax3.add_patch(Rectangle((p.vtx_x_mm - 15.25, -15.25), 30.5, 30.5, fc="#94a3b8", ec="white", lw=0.6, alpha=0.55))
    ax3.add_patch(Circle((p.gps_x_mm, 0.0), 15.0, fc="#e2e8f0", ec="#38bdf8", lw=1.0, alpha=0.65))
    # Prop circles
    for idx, (mx, my) in enumerate(p.motor_positions_xy):
        ax3.add_patch(Circle((mx, my), p.prop_mm / 2.0, fc="#26ade6", ec="#63c7f5", lw=1.1, alpha=0.14))
        ax3.add_patch(Circle((mx, my), p.motor_od_mm / 2.0, fc="#475569", ec="#cbd5e1", lw=0.8))
        ax3.text(mx, my, f"M{idx+1}", color="white", fontsize=7.0, ha="center", va="center", fontweight="bold")
    # Camera horizontal FOV cone (±25° clearance check cone)
    lens_x = p.cam_x_mm + 14.0
    fov_len = p.wheelbase_mm * 0.55
    for sgn in (-1.0, 1.0):
        ax3.plot([lens_x, lens_x + fov_len * math.cos(math.radians(25.0))],
                 [0.0, sgn * fov_len * math.sin(math.radians(25.0))], color="#facc15", lw=1.0, linestyle="--", alpha=0.75)
    lim = p.wheelbase_mm * 0.55 + p.prop_mm * 0.58
    ax3.set_xlim(-lim, lim)
    ax3.set_ylim(-lim, lim)
    ax3.set_aspect("equal", adjustable="box")
    ax3.grid(True, color="#223044", alpha=0.55, lw=0.6)
    ax3.text(
        0.02, 0.03,
        f"Prop-Prop: {clearances['prop_to_prop_mm']:.1f} mm  |  Prop-Plate: {clearances['prop_to_plate_mm']:.1f} mm\n"
        f"Camera FOV Clear: {'YES' if clearances['camera_fov_clear'] else 'NO'} (margin {clearances['camera_fov_margin_deg']:.1f} deg)",
        transform=ax3.transAxes,
        color="#d7e6f5",
        fontsize=7.8,
        bbox=dict(boxstyle="round,pad=0.35", fc="#1a2636", ec="#3c526e"),
    )
    ax3.tick_params(colors="#7c93ad", labelsize=8)
    ax3.set_xlabel("X [mm] (Forward +)", color="#9cb2ca", fontsize=8.5)
    ax3.set_ylabel("Y [mm] (Left +)", color="#9cb2ca", fontsize=8.5)

    # ---- Panel 4 (Bottom-Right): Canonical Motor Arm & Universal Mount Detail ----
    ax4 = fig.add_subplot(224, facecolor="#121b28")
    ax4.set_title(f"4. MOTOR ARM CNC/GMSH DETAIL (L={p.arm_length_mm:.1f} mm, t={p.arm_thick_mm:.1f} mm)", color="#cde0f5", fontsize=10.5, fontweight="bold")
    ax4.add_patch(MplPoly(arm_spec.outer, closed=True, fc="#344252", ec="#d7e6f5", lw=1.3))
    for cut in arm_spec.cutouts:
        ax4.add_patch(MplPoly(cut, closed=True, fc="#121b28", ec="#6ec6ff", lw=1.0))
    for sl in arm_spec.slots:
        ax4.add_patch(MplPoly(sl, closed=True, fc="#121b28", ec="#4ade80", lw=1.0))
    for hx, hy, hr in arm_spec.holes:
        ax4.add_patch(Circle((hx, hy), hr, fc="#121b28", ec="#f87171", lw=1.0))
    for hx, hy, hr in arm_spec.motor_holes:
        ax4.add_patch(Circle((hx, hy), hr, fc="#121b28", ec="#c084fc", lw=1.0))
    # Highlight ESC cooling tray footprint
    esc_x = max(54.0, min(p.arm_length_mm - p.arm_tip_r_mm - 22.0, 0.62 * p.arm_length_mm))
    if p.arm_length_mm - p.arm_tip_r_mm - 32.0 > 42.0:
        ax4.add_patch(Rectangle((esc_x - 15.0, -(p.arm_mid_width_mm - 1.0) / 2.0), 30.0, p.arm_mid_width_mm - 1.0,
                                fc="none", ec="#f59e0b", lw=1.2, linestyle="--"))
        ax4.text(esc_x, p.arm_mid_width_mm * 0.85, "ESC Cooling Tray", color="#fbbf24", fontsize=7.5, ha="center")
    ax4.annotate("Root Clamp\n3x M3 + Pin", xy=(6.0, p.arm_root_width_mm * 0.25), xytext=(2.0, p.arm_tip_r_mm + 9.0),
                 color="#fca5a5", fontsize=7.3, arrowprops=dict(arrowstyle="->", color="#fca5a5", lw=0.9))
    ax4.annotate("16-19 mm Slots\n+ 25x25 mm M3\n+ Ø9 mm Shaft", xy=(p.arm_length_mm, p.arm_tip_r_mm * 0.45),
                 xytext=(p.arm_length_mm - 56.0, p.arm_tip_r_mm + 8.0), color="#d8b4fe", fontsize=7.2,
                 arrowprops=dict(arrowstyle="->", color="#d8b4fe", lw=0.9))
    ax4.text(
        0.02, 0.03,
        f"Blue=Truss Pockets  |  Green=Zip-Tie / 16-19 Radial Slots  |  Purple=Ø9 Shaft / 25x25 M3\n"
        f"gmsh 3D Tet Mesh: {gmsh_info.get('nodes', 0)} nodes, {gmsh_info.get('tetrahedra', 0)} tets, minSICN={gmsh_info.get('min_sicn')}",
        transform=ax4.transAxes,
        color="#d7e6f5",
        fontsize=7.3,
        bbox=dict(boxstyle="round,pad=0.32", fc="#1a2636", ec="#3c526e"),
    )
    ax4.set_xlim(-18.0, p.arm_length_mm + p.arm_tip_r_mm + 16.0)
    ax4.set_ylim(-p.arm_tip_r_mm - 20.0, p.arm_tip_r_mm + 24.0)
    ax4.set_aspect("equal", adjustable="box")
    ax4.grid(True, color="#223044", alpha=0.55, lw=0.6)
    ax4.tick_params(colors="#7c93ad", labelsize=8)
    ax4.set_xlabel("Local Arm X [mm]", color="#9cb2ca", fontsize=8.5)
    ax4.set_ylabel("Local Arm Y [mm]", color="#9cb2ca", fontsize=8.5)

    plt.tight_layout(rect=[0.0, 0.0, 1.0, 0.945])
    fig.savefig(str(out_png), dpi=165, facecolor="#0d131d")
    plt.close(fig)


# ---------------------------------------------------------------------------
# Manufacturing, Cut List & Assembly Guide (Turkish)
# ---------------------------------------------------------------------------

def write_guide_md(
    p: FrameParams,
    parts_meta: list[dict[str, Any]],
    clearances: dict[str, Any],
    gmsh_info: dict[str, Any],
    cg_mm: tuple[float, float, float],
    frame_mass_g: float,
    printed_mass_g: float,
    out_md: Path,
) -> None:
    cnc_rows = [r for r in parts_meta if r["category"] in ("cnc_plate", "cnc_arm")]
    prt_rows = [r for r in parts_meta if r["category"] in ("printed_petg", "printed_tpu")]

    lines = [
        f"# {p.name} — Baskı, CNC Kesim ve Montaj Rehberi",
        "",
        f"> **Doğruluk Etiketi:** Geometri/kütle/açıklık kontrolleri **`[GERCEK 3B GEOMETRI]`** (`build123d` + `trimesh`), kol ağı **`[GERCEK COZUCU - GMSH 3B MESH]`** (`{gmsh_info.get('file')}`). Yapısal gerilme/reçine testi öncesi uçuş yükleri için `uav_static_fea.py` (veya CalculiX) ile doğrulayın.",
        "",
        "## 1. Gövde Özeti ve Açıklık Doğrulaması",
        "",
        "| Parametre | Değer | Kapı / Not |",
        "|---|---:|---|",
        f"| Motor Sayısı / Düzen | `{p.n_motors}` motor / `{p.layout.upper()}` | `{p.prop_in:.1f}\"` ({p.prop_mm:.1f} mm) pervane |",
        f"| Diyagonal Wheelbase | `{p.wheelbase_mm:.1f} mm` | Kol boyu: `{p.arm_length_mm:.1f} mm` |",
        f"| Pervane Uç-Uç Açıklık | `{clearances['prop_to_prop_mm']:.1f} mm` | Hedef `>= 20 mm` ({'PASS' if clearances['prop_to_prop_mm'] >= 20 else 'FAIL'}) |",
        f"| Pervane – Gövde Plakası | `{clearances['prop_to_plate_mm']:.1f} mm` | Hedef `>= 12 mm` ({'PASS' if clearances['prop_to_plate_mm'] >= 12 else 'FAIL'}) |",
        f"| Pervane – Kol/ESC (Dikey) | `{clearances['prop_to_arm_esc_vert_mm']:.1f} mm` | Pervane altı akış payı |",
        f"| Alt Gövde / Pil – Zemin | `{clearances['belly_ground_mm']:.1f} mm` | Hedef `>= 20 mm` ({'PASS' if clearances['belly_ground_mm'] >= 20 else 'FAIL'}) |",
        f"| Kamera – Zemin | `{clearances['camera_ground_mm']:.1f} mm` | 19×19 mm EO/FPV yuva |",
        f"| İç Stack Boşluk (FC Üstü) | `{clearances['stack_internal_headroom_mm']:.1f} mm` | Standoff iç yükseklik: `{p.standoff_h_mm:.0f} mm` |",
        f"| Kamera FOV Pervane Temizliği | `{'AÇIK' if clearances['camera_fov_clear'] else 'KISITLI'}` | Marj `{clearances['camera_fov_margin_deg']:.1f}°` |",
        f"| Tahmini Ağırlık Merkezi (CG) | `x={cg_mm[0]:.1f}, y={cg_mm[1]:.1f}, z={cg_mm[2]:.1f} mm` | Uçuşta pili kaydırıp `(0,0)` yakınına al |",
        f"| Yapısal Şasi Kütlesi (CF+PETG+TPU+Standoff) | `{frame_mass_g:.1f} g` | Sadece 3B baskı parçaları: `{printed_mass_g:.1f} g` |",
        f"| `gmsh` 3B Ağ (`arm_0.msh`) | `{gmsh_info.get('nodes', 0)}` düğüm / `{gmsh_info.get('tetrahedra', 0)}` tet | `minSICN = {gmsh_info.get('min_sicn')}` |",
        "",
        "## 2. CNC Karbon Fiber Plaka ve Kol Kesim Listesi (DXF)",
        "",
        "| Parça | Adet | Malzeme / Kalınlık | DXF Dosyası | Birim Kütle (g) | Watertight |",
        "|---|---:|---|---|---:|---|",
    ]
    for r in cnc_rows:
        lines.append(f"| `{r['name']}` | {r['qty']} | `{r['material']}` / `{r['bbox_mm'][2]:.1f} mm` | `{r.get('dxf') or '-'}` | {r['mass_g']:.1f} | `{r['watertight']}` |")

    lines.extend([
        "",
        "> **Not:** Tüm `.dxf` dosyaları R2010 katmanlıdır (`OUTER`, `CUTOUTS`, `SLOTS`, `HOLES_M3`, `MOTOR_HOLES`). Karbon plaka yerine prototip amaçlı PETG/PA-CF 3B baskı yapılacaksa ilgili `.stl` dosyaları aynı dizindedir.",
        "",
        "## 3. 3B Baskı Parça Listesi ve OrcaSlicer Ayarları",
        "",
        "| Parça | Adet | Malzeme | Önerilen Baskı Ayarı | STL | Birim Kütle (g) |",
        "|---|---:|---|---|---|---:|",
    ])
    for r in prt_rows:
        mat = r["material"]
        slicer = "0.2mm, 3 duvar, %35 gyroid" if mat == "PETG" else "0.2mm, 3 duvar, %25 gyroid (esnek)"
        lines.append(f"| `{r['name']}` | {r['qty']} | `{mat}` | {slicer} | `{r['stl']}` | {r['mass_g']:.1f} |")

    lines.extend([
        "",
        "**Genel OrcaSlicer / Malzeme Notları:**",
        "- Motor ısısına yakın parçalar (`esc_cooling_tray`, `power_port_mount`) mutlaka **PETG / ASA / PA-CF** ile basılmalıdır (PLA güneş altında ve ESC ısısında yumuşar!).",
        "- `skid_foot_L/R` için **TPU 95A** iniş darbe sönümü sağlar; elinizde yoksa PETG kullanılabilir.",
        "- Nozul: `0.4 mm`, tabla sıcaklığı PETG için `75–80 °C`, fan `%30–%50`, destek (support) yalnızca `power_port_mount` XT cebi içinde gerekebilir.",
        "",
        "## 4. Bağlantı Elemanları, Karbon Çubuk ve Kablo Listesi",
        "",
        f"- **Alüminyum M3 Standoff:** `{len(p.standoff_xy)}×` M3×`{p.standoff_h_mm:.0f} mm` (tırtıllı / altıgen)",
        f"- **GPS Direği (CF Boru):** `1×` Ø`8×6 mm`, boy `{p.gps_mast_h_mm + 14.0:.0f} mm`",
        f"- **Kol Kökü Cıvataları:** `{p.n_motors * 3}×` M3×`{p.plate_thick_mm + p.arm_thick_mm + p.mid_thick_mm + 4.0:.0f} mm` (12.9 sınıf çelik) + `{p.n_motors * 3}×` M3 nyloc somun + `{p.n_motors}×` M2.5 hizalamalı pim",
        f"- **Üst/Alt Plaka Standoff Cıvataları:** `{len(p.standoff_xy) * 2}×` M3×8 mm (mavi Loctite 242 önerilir)",
        f"- **Motor Montaj Cıvataları:** `{p.n_motors * 4}×` M3×`{p.arm_thick_mm + 3.5:.0f} mm` (`16×16` / `19×19` slot + `25×25 mm` paterni mevcut; bobine temas etmediğini kontrol et!)",
        "- **Merkez Stack (FC + 4-in-1 ESC / PDB):** `4×` M3×28 mm uzun cıvata + `4×` kauçuk damper + `8×` M3 naylon somun (`30.5×30.5` ve `20×20 mm` çift patern)",
        "- **İniş Takımı & Pil Kızakları:** `8×` M3×10 mm (skid üst flanş) + `4×` M3×8 mm (`battery_tray`) + `2×` 20 mm genişliğinde Velcro pil kayışı",
        "- **Kablo Toplama:** `12–16×` ince plastik kelepçe (zip-tie, kol üzerindeki yan yarıklardan geçirilir)",
        f"- **Güç Konnektörü & Kapasitör:** `1×` `{p.xt_type}` + `1×` 1000 µF 35V Low-ESR kapasitör (`power_port_mount` içine)",
        "",
        "## 5. Adım Adım Montaj Sırası",
        "",
        "1. **Kuru Uyum Kontrolü:** CNC/baskı deliklerini M3 matkapla hafifçe temizleyin (`Ø3.2–3.3 mm`). `arm_0..N` kollarını `bottom_plate` ve `mid_plate` arasına sıkıştırıp hizalama pimlerini ve 3'er M3 cıvatayı çapraz sıkın.",
        "2. **İniş Takımı ve Pil Kızağı:** `skid_L/R` ve `skid_foot_L/R` TPU tabanlarını `skid_crossbar` çapraz köprüleri üzerinden alt plakaya 4× M3 ile bağlayın. Alt pil montajı kullanıyorsanız `battery_tray` parçasını merkezleyip kayışları geçirin.",
        "3. **ESC Soğutma ve Motorlar:** Her kola `esc_cooling_tray` + motoru (`16–19` veya `25×25 mm`) mavi Loctite ile sabitleyin; 3 faz motor kablolarını kol üstündeki zip-tie yarıklarından merkeze alın.",
        f"4. **Merkez Elektronik Stack & VTX:** Kauçuk damperler üzerine `4-in-1 ESC / KARTAL_PDB`, üstüne `FC` (USB-C portu sol `+Y` yöne bakacak şekilde), arka yuvaya `VTX` (`25.5×25.5` veya `20×20 mm`) monte edin. `power_port_mount` içine `{p.xt_type}` + Low-ESR kapasitörü yerleştirin.",
        "5. **Kamera Kafesi ve Arka Antenler:** `19×19 mm` FPV/EO kamerayı `cam_plate_L/R` arasına takın (M2.2 pivot + kavisli `0°–45°` eğim yarığı). `vtx_antenna_mount` ve `elrs_t_mount` arka tabanlarını oturtun.",
        "6. **Üst Plaka ve GPS Direği:** Çevre standoff cıvatalarını sıkın, `gps_mast_base` + Ø8 mm CF boru + `gps_puck_mount` modülünü üst arka plakaya takın (pusula oku `+X` ileriye bakmalı!).",
        "7. **Uçuş Öncesi Güvenlik Kapıları:** Multimetre ile kısa devre kontrolü → **Smoke Stopper** ile ilk enerji → pervanesiz motor sıra/yön testi → ivmeölçer/pusula/failsafe → `(0,0)` CG dengeleme → 1 m alçak hover testi.",
        "",
    ])
    out_md.write_text("\n".join(lines), encoding="utf-8")


# ---------------------------------------------------------------------------
# Export Utilities & Main Pipeline
# ---------------------------------------------------------------------------

def _export_part(
    solid,
    stem: str,
    out_dir: Path,
    category: str,
    material: str,
    qty: int,
    dxf_spec: Plate2DSpec | None = None,
) -> dict[str, Any]:
    import build123d as b3d
    import trimesh

    stl_path = out_dir / f"{stem}.stl"
    step_path = out_dir / f"{stem}.step"
    b3d.export_step(solid, str(step_path))
    b3d.export_stl(solid, str(stl_path), tolerance=0.06, angular_tolerance=0.22)
    dxf_name = None
    if dxf_spec is not None:
        dxf_path = out_dir / f"{stem}.dxf"
        export_spec_to_dxf(dxf_spec, dxf_path)
        dxf_name = dxf_path.name

    tm = trimesh.load(str(stl_path), force="mesh")
    wt = bool(tm.is_watertight)
    vol_mm3 = float(abs(solid.volume))
    ext = [round(float(x), 2) for x in (tm.bounds[1] - tm.bounds[0])]
    mass_g = round(vol_mm3 * DENSITY.get(material, 1.27e-3), 2)
    return {
        "name": stem,
        "category": category,
        "material": material,
        "qty": int(qty),
        "volume_mm3": round(vol_mm3, 1),
        "mass_g": mass_g,
        "total_mass_g": round(mass_g * qty, 2),
        "bbox_mm": ext,
        "watertight": wt,
        "stl": stl_path.name,
        "step": step_path.name,
        "dxf": dxf_name,
    }


def _solid_to_trimesh(solid, tol: float = 0.25, ang_tol: float = 0.45):
    import tempfile
    import build123d as b3d
    import trimesh

    with tempfile.NamedTemporaryFile(suffix=".stl", delete=False) as tmp:
        tmp_path = Path(tmp.name)
    try:
        b3d.export_stl(solid, str(tmp_path), tolerance=tol, angular_tolerance=ang_tol)
        return trimesh.load(str(tmp_path), force="mesh")
    finally:
        try:
            tmp_path.unlink(missing_ok=True)
        except Exception:
            pass


def build_multirotor(args: argparse.Namespace) -> dict[str, Any]:
    import build123d as b3d
    import trimesh

    spec: dict[str, Any] = {}
    if args.spec_json and Path(args.spec_json).exists():
        spec = json.loads(Path(args.spec_json).read_text(encoding="utf-8"))

    p = compute_frame_params(args, spec)
    out_dir = Path(args.out_dir).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    # ------------------------------------------------------------------
    # 1. Build 2D Specs (single source of truth for DXF + 3D plates)
    # ------------------------------------------------------------------
    bot_spec = build_plate_spec(p, "bottom")
    mid_spec = build_plate_spec(p, "mid")
    top_spec = build_plate_spec(p, "top")
    arm_spec = build_arm_spec(p)
    cam_l_spec = build_cam_plate_spec(p, "L")
    cam_r_spec = build_cam_plate_spec(p, "R")
    skid_l_spec = build_skid_spec(p, "L")
    skid_r_spec = build_skid_spec(p, "R")
    vtx_spec = build_vtx_rear_spec(p)

    # Build canonical flat solids
    s_bot = spec_to_b3d_solid(bot_spec)
    s_mid = spec_to_b3d_solid(mid_spec)
    s_top = spec_to_b3d_solid(top_spec)
    s_arm0 = spec_to_b3d_solid(arm_spec)
    s_cam_l = spec_to_b3d_solid(cam_l_spec)
    s_cam_r = spec_to_b3d_solid(cam_r_spec)
    s_skid_l = spec_to_b3d_solid(skid_l_spec)
    s_skid_r = spec_to_b3d_solid(skid_r_spec)
    s_vtx_b = spec_to_b3d_solid(vtx_spec)

    # 3D printed functional mounts (built flat in printable orientation)
    s_esc_tray = make_esc_cooling_tray(p)
    s_bat_tray = make_battery_tray(p)
    s_gps_base = make_gps_mast_base(p)
    s_gps_puck = make_gps_puck_mount()
    s_elrs_t = make_elrs_t_mount()
    s_pwr_mnt = make_power_port_mount(p)
    s_skid_foot = make_skid_foot(p)
    s_skid_xbar = make_skid_crossbar(p)

    # ------------------------------------------------------------------
    # 2. Export individual printable/CNC parts (.stl, .step, .dxf) & audit watertightness
    # ------------------------------------------------------------------
    parts_meta: list[dict[str, Any]] = [
        _export_part(s_bot, "bottom_plate", out_dir, "cnc_plate", "CF_3K", 1, bot_spec),
        _export_part(s_mid, "mid_plate", out_dir, "cnc_plate", "CF_3K", 1, mid_spec),
        _export_part(s_top, "top_plate", out_dir, "cnc_plate", "CF_3K", 1, top_spec),
        _export_part(s_arm0, "arm_0", out_dir, "cnc_arm", "CF_3K", p.n_motors, arm_spec),
        _export_part(s_cam_l, "cam_plate_L", out_dir, "cnc_plate", "CF_3K", 1, cam_l_spec),
        _export_part(s_cam_r, "cam_plate_R", out_dir, "cnc_plate", "CF_3K", 1, cam_r_spec),
        _export_part(s_skid_l, "skid_L", out_dir, "cnc_plate", "CF_3K", 1, skid_l_spec),
        _export_part(s_skid_r, "skid_R", out_dir, "cnc_plate", "CF_3K", 1, skid_r_spec),
        _export_part(s_vtx_b, "vtx_antenna_mount", out_dir, "printed_petg", "PETG", 1, vtx_spec),
        _export_part(s_esc_tray, "esc_cooling_tray", out_dir, "printed_petg", "PETG", p.n_motors),
        _export_part(s_bat_tray, "battery_tray", out_dir, "printed_petg", "PETG", 1),
        _export_part(s_gps_base, "gps_mast_base", out_dir, "printed_petg", "PETG", 1),
        _export_part(s_gps_puck, "gps_puck_mount", out_dir, "printed_petg", "PETG", 1),
        _export_part(s_elrs_t, "elrs_t_mount", out_dir, "printed_petg", "PETG", 1),
        _export_part(s_pwr_mnt, "power_port_mount", out_dir, "printed_petg", "PETG", 1),
        _export_part(s_skid_foot, "skid_foot", out_dir, "printed_tpu", "TPU", 2),
        _export_part(s_skid_xbar, "skid_crossbar", out_dir, "printed_petg", "PETG", 2),
    ]

    all_watertight = all(item["watertight"] for item in parts_meta)
    if not all_watertight:
        bad = [item["name"] for item in parts_meta if not item["watertight"]]
        p.warnings.append(f"Non-watertight STLs detected: {bad}")

    # ------------------------------------------------------------------
    # 3. Position All Parts in Global 3D Assembly Frame (clone every reused solid!)
    # ------------------------------------------------------------------
    def _clone(s):
        return copy.copy(s)

    placed: list[tuple[str, Any, tuple[float, float, float], float]] = []
    placed.append(("bottom_plate", _clone(s_bot), (0.20, 0.23, 0.28), 1.0))
    placed.append(("mid_plate", b3d.Pos(0.0, 0.0, p.z_mid_bot) * _clone(s_mid), (0.25, 0.29, 0.35), 1.0))
    placed.append(("top_plate", b3d.Pos(0.0, 0.0, p.z_top_bot) * _clone(s_top), (0.22, 0.26, 0.31), 1.0))

    esc_x_local = max(54.0, min(p.arm_length_mm - p.arm_tip_r_mm - 22.0, 0.62 * p.arm_length_mm))
    for idx, ((ax, ay), ang) in enumerate(zip(p.arm_anchors_xy, p.arm_angles_deg)):
        arm_placed = b3d.Pos(ax, ay, p.z_arm_bot) * b3d.Rot(0.0, 0.0, ang) * _clone(s_arm0)
        placed.append((f"arm_{idx}", arm_placed, (0.28, 0.33, 0.40), 1.0))
        if p.arm_length_mm - p.arm_tip_r_mm - 32.0 > 42.0:
            ex, ey = _transform_local_to_global(esc_x_local, 0.0, (ax, ay), ang)
            tray_p = b3d.Pos(ex, ey, p.z_arm_top) * b3d.Rot(0.0, 0.0, ang) * _clone(s_esc_tray)
            placed.append((f"esc_cooling_tray_{idx}", tray_p, (0.85, 0.48, 0.15), 1.0))

    # Camera side plates: built in XY (X=forward, Y=up, Z=thickness) -> rotate +90° around X so local +Y maps to global +Z!
    cam_y_l = +(p.cam_inner_w_mm / 2.0 + 2.5)
    cam_y_r = -(p.cam_inner_w_mm / 2.0)
    placed.append(("cam_plate_L", b3d.Pos(p.cam_x_mm, cam_y_l, p.z_mid_top) * b3d.Rot(90.0, 0.0, 0.0) * _clone(s_cam_l), (0.30, 0.36, 0.44), 1.0))
    placed.append(("cam_plate_R", b3d.Pos(p.cam_x_mm, cam_y_r, p.z_mid_top) * b3d.Rot(90.0, 0.0, 0.0) * _clone(s_cam_r), (0.30, 0.36, 0.44), 1.0))

    # Landing skids (rotate +90° around X so local +Y=up maps to global +Z) + transverse crossbar bridges
    placed.append(("skid_L", b3d.Pos(0.0, p.skid_y_mm + 1.75, 0.0) * b3d.Rot(90.0, 0.0, 0.0) * _clone(s_skid_l), (0.24, 0.28, 0.34), 1.0))
    placed.append(("skid_R", b3d.Pos(0.0, -p.skid_y_mm + 1.75, 0.0) * b3d.Rot(90.0, 0.0, 0.0) * _clone(s_skid_r), (0.24, 0.28, 0.34), 1.0))
    placed.append(("skid_foot_L", b3d.Pos(0.0, p.skid_y_mm, p.z_ground_mm) * _clone(s_skid_foot), (0.18, 0.20, 0.23), 1.0))
    placed.append(("skid_foot_R", b3d.Pos(0.0, -p.skid_y_mm, p.z_ground_mm) * _clone(s_skid_foot), (0.18, 0.20, 0.23), 1.0))
    placed.append(("skid_crossbar_F", b3d.Pos(24.0, 0.0, -5.0) * _clone(s_skid_xbar), (0.85, 0.48, 0.15), 1.0))
    placed.append(("skid_crossbar_R", b3d.Pos(-24.0, 0.0, -5.0) * _clone(s_skid_xbar), (0.85, 0.48, 0.15), 1.0))

    # VTX rear vertical bulkhead: local X=width -> global Y, local Y=height -> global Z
    vtx_wall_p = b3d.Pos(-p.x_rear_mm + 6.25, 0.0, p.z_mid_top) * b3d.Rot(0.0, 0.0, 90.0) * b3d.Rot(90.0, 0.0, 0.0) * _clone(s_vtx_b)
    placed.append(("vtx_antenna_mount", vtx_wall_p, (0.85, 0.48, 0.15), 1.0))

    # Battery tray (under skid_crossbars when battery_mount=="bottom", or atop top_plate when battery_mount=="top")
    if p.battery_mount == "bottom":
        bat_tray_p = b3d.Pos(p.battery_center_xyz[0], 0.0, -3.4) * b3d.Rot(180.0, 0.0, 0.0) * _clone(s_bat_tray)
    else:
        bat_tray_p = b3d.Pos(p.battery_center_xyz[0], 0.0, p.z_top_top) * _clone(s_bat_tray)
    placed.append(("battery_tray", bat_tray_p, (0.85, 0.48, 0.15), 1.0))

    # GPS mast base + puck mount
    placed.append(("gps_mast_base", b3d.Pos(p.gps_x_mm, 0.0, p.z_top_top) * _clone(s_gps_base), (0.85, 0.48, 0.15), 1.0))
    placed.append(("gps_puck_mount", b3d.Pos(p.gps_x_mm, 0.0, p.z_top_top + p.gps_mast_h_mm) * _clone(s_gps_puck), (0.85, 0.48, 0.15), 1.0))

    # ELRS T-mount at rear tail
    placed.append(("elrs_t_mount", b3d.Pos(-p.x_rear_mm - 4.0, 0.0, p.z_top_bot - 6.0) * _clone(s_elrs_t), (0.85, 0.48, 0.15), 1.0))

    # Power port bracket + cap cradle
    placed.append(("power_port_mount", b3d.Pos(-p.x_rear_mm + 20.0, -10.0, p.z_mid_top) * _clone(s_pwr_mnt), (0.85, 0.48, 0.15), 1.0))

    # Hardware & Reference Solids
    refs = make_reference_solids(p)
    for rname, (rsolid, _rcat, rcol, ralpha) in refs.items():
        placed.append((rname, rsolid, rcol, ralpha))

    # ------------------------------------------------------------------
    # 4. Export ASSEMBLY.step & ASSEMBLY.stl
    # ------------------------------------------------------------------
    asm_step = out_dir / "ASSEMBLY.step"
    asm_stl = out_dir / "ASSEMBLY.stl"
    compound_shapes = [s for name, s, _, _ in placed if not name.startswith("ref_prop_")]
    compound = b3d.Compound(children=compound_shapes)
    b3d.export_step(compound, str(asm_step))

    scene_meshes: list[tuple[str, Any, tuple[float, float, float], float]] = []
    stl_combine: list[Any] = []
    for name, solid, col, alpha in placed:
        tm = _solid_to_trimesh(solid, tol=0.22, ang_tol=0.42)
        scene_meshes.append((name, tm, col, alpha))
        if not name.startswith("ref_prop_"):
            stl_combine.append(tm)
    combined_tm = trimesh.util.concatenate(stl_combine)
    combined_tm.export(str(asm_stl))

    # ------------------------------------------------------------------
    # 5. Frame & Full Assembly Mass + 3D CG Audit
    # ------------------------------------------------------------------
    printed_mass_g = sum(r["total_mass_g"] for r in parts_meta if r["category"] in ("printed_petg", "printed_tpu"))
    cnc_mass_g = sum(r["total_mass_g"] for r in parts_meta if r["category"] in ("cnc_plate", "cnc_arm"))
    # Include standoffs & GPS mast rod in structural frame mass
    standoff_vol = math.pi * (2.5 ** 2) * p.standoff_h_mm * len(p.standoff_xy)
    standoff_mass = standoff_vol * DENSITY["AL_6061"] * 0.55  # hollow M3 bored aluminum
    rod_mass = math.pi * (4.0 ** 2 - 3.0 ** 2) * (p.gps_mast_h_mm + 14.0) * DENSITY["CF_3K"]
    frame_mass_g = cnc_mass_g + printed_mass_g + standoff_mass + rod_mass

    # Approximate full 3D CG using positioned structural + key hardware masses
    cg_items: list[tuple[float, np.ndarray]] = []
    for name, solid, _, _ in placed:
        if name.startswith("ref_prop_") or name.startswith("ref_blade_"):
            continue
        c = solid.center()
        pos = np.array([float(c.X), float(c.Y), float(c.Z)])
        vol = float(abs(solid.volume))
        if name == "ref_battery":
            m = vol * DENSITY["LIPO"]
        elif name == "ref_payload":
            m = max(10.0, p.payload_g)
        elif name.startswith("ref_motor_"):
            m = max(28.0, (p.motor_od_mm / 38.0) ** 2.3 * 95.0)
        elif name in ("ref_esc_pdb", "ref_fc", "ref_vtx"):
            m = 32.0 if name == "ref_esc_pdb" else (14.0 if name == "ref_fc" else 35.0)
        elif name == "ref_camera":
            m = 16.0
        elif name == "ref_gps":
            m = 28.0
        elif name.startswith("standoff_"):
            m = vol * DENSITY["AL_6061"] * 0.55
        elif name == "gps_mast_rod":
            m = vol * DENSITY["CF_3K"] * 0.44
        elif name.startswith("arm_") or "plate" in name or name.startswith("skid_L") or name.startswith("skid_R"):
            m = vol * DENSITY["CF_3K"]
        elif "skid_foot" in name:
            m = vol * DENSITY["TPU"]
        else:
            m = vol * DENSITY["PETG"]
        cg_items.append((m, pos))

    total_m = sum(m for m, _ in cg_items)
    cg_vec = sum(m * pos for m, pos in cg_items) / max(1e-6, total_m)
    cg_tuple = (round(float(cg_vec[0]), 2), round(float(cg_vec[1]), 2), round(float(cg_vec[2]), 2))

    # ------------------------------------------------------------------
    # 6. Clearances & Real gmsh 3D Mesh
    # ------------------------------------------------------------------
    clearances = run_clearance_audit(p)
    if not clearances["all_ok"]:
        p.warnings.append(f"Clearance gate warning: {clearances}")

    if args.no_gmsh:
        gmsh_info = {"tag": "[SKIPPED]", "file": None, "nodes": 0, "tetrahedra": 0, "min_sicn": None, "status": "SKIPPED"}
    else:
        gmsh_info = run_gmsh_arm_mesh(out_dir / "arm_0.step", out_dir / "arm_0.msh")

    # ------------------------------------------------------------------
    # 7. High-DPI Renders (4view.png + internal_stack_cutaway.png)
    # ------------------------------------------------------------------
    render_4v = out_dir / "4view.png"
    render_cut = out_dir / "internal_stack_cutaway.png"
    if not args.no_render:
        render_4view(p, clearances, cg_tuple, scene_meshes, render_4v)
        render_internal_stack_cutaway(p, arm_spec, clearances, gmsh_info, scene_meshes, render_cut)

    # ------------------------------------------------------------------
    # 8. Turkish Guide + Machine-Readable cad_report.json
    # ------------------------------------------------------------------
    guide_md = out_dir / "BASKI_VE_MONTAJ_REHBERI.md"
    write_guide_md(p, parts_meta, clearances, gmsh_info, cg_tuple, frame_mass_g, printed_mass_g, guide_md)

    status = "PASS" if (all_watertight and clearances["all_ok"] and gmsh_info.get("status") in ("OK", "SKIPPED")) else "REVIEW"
    dxf_list = [r["dxf"] for r in parts_meta if r["dxf"]]

    report = {
        "mode": "multirotor",
        "tag": "[GERCEK 3B GEOMETRI]",
        "name": p.name,
        "status": status,
        "layout": p.layout,
        "n_motors": p.n_motors,
        "prop_in": p.prop_in,
        "prop_mm": p.prop_mm,
        "wheelbase_mm": p.wheelbase_mm,
        "arm_length_mm": p.arm_length_mm,
        "plate_thick_mm": p.plate_thick_mm,
        "arm_thick_mm": p.arm_thick_mm,
        "standoff_h_mm": p.standoff_h_mm,
        "battery_mount": p.battery_mount,
        "battery_mm": list(p.battery_mm),
        "payload_g": p.payload_g,
        "payload_mm": list(p.payload_mm),
        "parts": parts_meta,
        "all_watertight": all_watertight,
        "total_printed_mass_g": round(printed_mass_g, 2),
        "total_cnc_mass_g": round(cnc_mass_g, 2),
        "total_frame_mass_g": round(frame_mass_g, 2),
        "estimated_auw_g": round(total_m, 1),
        "cg_mm": {"x": cg_tuple[0], "y": cg_tuple[1], "z": cg_tuple[2]},
        "clearances": clearances,
        "gmsh_mesh": gmsh_info,
        "renders": {
            "4view": render_4v.name,
            "internal_stack_cutaway": render_cut.name,
        },
        "files": {
            "assembly_step": asm_step.name,
            "assembly_stl": asm_stl.name,
            "guide_md": guide_md.name,
            "dxf_files": dxf_list,
        },
        "warnings": p.warnings,
    }
    report_path = out_dir / "cad_report.json"
    report_path.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")

    print(f"[GERCEK 3B GEOMETRI] {p.name} | {p.n_motors}m {p.layout.upper()} {p.prop_in:.1f}\" | WB={p.wheelbase_mm:.1f} mm | Status={status}")
    print(f"  Clearances   : prop-prop={clearances['prop_to_prop_mm']:.1f} mm | prop-plate={clearances['prop_to_plate_mm']:.1f} mm | belly-ground={clearances['belly_ground_mm']:.1f} mm | all_ok={clearances['all_ok']}")
    print(f"  Watertight   : {all_watertight} ({len(parts_meta)} exported parts, {len(dxf_list)} DXFs)")
    print(f"  Mass / CG    : frame={frame_mass_g:.1f} g (printed={printed_mass_g:.1f} g), est AUW={total_m:.1f} g, CG=({cg_tuple[0]:.1f}, {cg_tuple[1]:.1f}, {cg_tuple[2]:.1f}) mm")
    print(f"  gmsh arm_0   : {gmsh_info.get('nodes')} nodes, {gmsh_info.get('tetrahedra')} tets, minSICN={gmsh_info.get('min_sicn')} [{gmsh_info.get('status')}]")
    print(f"  Output dir   : {out_dir}")
    for w in p.warnings:
        print(f"  [WARN] {w}")
    return report


def main() -> None:
    ap = argparse.ArgumentParser(description="Parametric Multirotor 3D CAD Engine (4/6/8 motors, X/Deadcat)")
    ap.add_argument("--mode", choices=["multirotor"], default="multirotor")
    ap.add_argument("--out-dir", type=Path, default=Path("./uav_mr_cad_out"))
    ap.add_argument("--name", default=None)
    ap.add_argument("--mass-kg", type=float, default=None)
    ap.add_argument("--n-motors", type=int, choices=[4, 6, 8], default=None)
    ap.add_argument("--prop-in", type=float, default=None)
    ap.add_argument("--wheelbase-mm", type=float, default=None)
    ap.add_argument("--layout", choices=["x", "deadcat"], default=None)
    ap.add_argument("--motor-mount-mm", default=None, help="e.g. 16x16, 19x19, 25x25")
    ap.add_argument("--battery-mm", default=None, help="LxWxH in mm, e.g. 148x50x46")
    ap.add_argument("--battery-mount", choices=["bottom", "top"], default=None)
    ap.add_argument("--payload-g", type=float, default=None)
    ap.add_argument("--plate-thick-mm", type=float, default=None)
    ap.add_argument("--arm-thick-mm", type=float, default=None)
    ap.add_argument("--standoff-h-mm", type=float, default=None)
    ap.add_argument("--spec-json", type=Path, default=None)
    ap.add_argument("--no-gmsh", action="store_true")
    ap.add_argument("--no-render", action="store_true")
    args = ap.parse_args()

    build_multirotor(args)


if __name__ == "__main__":
    main()
