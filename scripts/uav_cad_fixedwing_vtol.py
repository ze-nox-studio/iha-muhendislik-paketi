#!/usr/bin/env python3
"""
[GERCEK CAD + ANALITIK KUTLE] Parametrik Sabit Kanat & QuadPlane VTOL 3B CAD Motoru
- Motor: build123d (OCCT) + trimesh + gmsh + matplotlib golgeli teknik cizim
- Opsiyonel: Blender beauty render (--blender-render, tooling_status.json uzerinden)
- 220x220x250 mm baski tablasina otomatik bolunmus, ICI DOLU gercek muhendislik tasarimi:
  * Govde: fuse_front, fuse_mid (gerekirse fuse_mid_2), fuse_rear, canopy_hatch (miknatis/dudak),
           3.0-3.5 mm gercek kabuk et kalinligi, ic bolme duvarlari (bulkhead),
           burun 19x19 mm kamera/payload yuvasi + duz lens acikligi,
           NACA sogutma giris + arka egzoz menfezleri,
           kizakli battery_tray_PETG (kayis yariklari + ray + CG ayar delikleri),
           aviyonik raf + M3 pirinc insert kuleleri (FC 30.5x30.5/20x20 + PDB 65x45),
           ust duz GPS yuvasi, yan ELRS/VTX cepleri + anten delikleri,
           ic kablo kanallari, arka firewall_PETG (16x19/19x19/19x25/25x25 + sogutma yariklari).
  * Kanat: NACA 2412->2410 (veya data/airfoils/*.dat), 2-3 deg washout,
           her 45-55 mm hafifletme delikli kaburgalar (ribs), cift CF spar kanali (OD+0.3 mm),
           kablo tuneli, ayri aileron + mentese boslugu + servo cebi.
  * Kuyruk: Cift karbon boom (12x10 mm) + PETG boom kelepceleri (boom_pod_L/R) + H-tail
            (hstab + ayri elevator, vfin_L/R + ayri rudder_L/R).
  * VTOL (--mode vtol): 2+2 QuadPlane kaldirma motor podlari (M3 delik deseni + ESC sogutma cebi)
            + 3B pervane-kanat / pervane-govde / pervane-itici / pervane-kuyruk bosluk dogrulamasi.

Kullanim (uav_factory.py ile tam uyumlu):
  python uav_cad_fixedwing_vtol.py --mode fixed_wing --out-dir DIR --name NAME \
      --mass-kg 1.8 --span-m 1.6 --chord-m 0.21
"""
from __future__ import annotations

import argparse
import json
import math
import shutil
import subprocess
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

# Safe import of CAD/mesh/plot libs
import build123d as b3d
import trimesh
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
from matplotlib.patches import Circle, Rectangle, Polygon as MplPolygon

SKILL_ROOT = Path(__file__).resolve().parent.parent
AIRFOIL_DIR = SKILL_ROOT / "data" / "airfoils"
TOOLING_JSON = SKILL_ROOT / "data" / "tooling_status.json"

BED_X = 220.0
BED_Y = 220.0
BED_Z = 250.0


# ---------------------------------------------------------------------------
# 1. PARAMETRIC AIRCRAFT CONFIGURATION
# ---------------------------------------------------------------------------

def parse_pair(s: str, default: tuple[float, float]) -> tuple[float, float]:
    try:
        parts = [float(p.strip()) for p in s.lower().replace("×", "x").split("x") if p.strip()]
        if len(parts) == 2:
            return (parts[0], parts[1])
    except Exception:
        pass
    return default


def parse_triplet(s: str, default: tuple[float, float, float]) -> tuple[float, float, float]:
    try:
        parts = [float(p.strip()) for p in s.lower().replace("×", "x").split("x") if p.strip()]
        if len(parts) == 3:
            return (parts[0], parts[1], parts[2])
    except Exception:
        pass
    return default


@dataclass
class AircraftConfig:
    mode: str  # fixed_wing | vtol
    name: str
    out_dir: Path
    mass_kg: float
    span_mm: float
    root_chord_mm: float
    tip_chord_mm: float
    airfoil: str = "naca2412"
    tip_airfoil: str = "naca2410"
    tail_airfoil: str = "naca0010"
    washout_deg: float = 2.5
    sweep_deg: float = 0.0
    dihedral_deg: float = 0.0
    pusher_prop_in: float = 13.0
    lift_prop_in: float = 10.0
    pusher_mount_mm: tuple[float, float] = (19.0, 25.0)
    lift_mount_mm: tuple[float, float] = (19.0, 19.0)
    battery_mm: tuple[float, float, float] = (145.0, 44.0, 44.0)  # L x W x H
    pdb_mm: tuple[float, float] = (75.0, 55.0)
    pdb_standoff_mm: tuple[float, float] = (65.0, 45.0)
    payload_g: float = 500.0
    main_spar_od_mm: float = 10.0
    sec_spar_od_mm: float = 6.0
    boom_od_mm: float = 12.0
    hstab_spar_od_mm: float = 6.0
    spar_clearance_mm: float = 0.30
    fuse_wall_mm: float = 3.2
    wing_wall_mm: float = 1.8
    rib_spacing_mm: float = 48.0
    rib_thick_mm: float = 2.2
    blender_render: bool = False

    # Derived geometry (computed in solve_layout)
    mac_mm: float = 0.0
    fuse_len_mm: float = 0.0
    fuse_w_mm: float = 0.0
    fuse_h_mm: float = 0.0
    fuse_splits_mm: list[float] = field(default_factory=list)
    wing_le_x_mm: float = 0.0
    wing_root_z_mm: float = 0.0
    bat_center_x_mm: float = 0.0
    bat_z_bot_mm: float = 0.0
    deck_z_mm: float = 0.0
    fc_x_mm: float = 0.0
    pdb_x_mm: float = 0.0
    gps_x_mm: float = 0.0
    boom_y_mm: float = 0.0
    boom_z_mm: float = 0.0
    boom_x_front_mm: float = 0.0
    boom_x_rear_mm: float = 0.0
    vtol_x_front_mm: float = 0.0
    vtol_x_rear_mm: float = 0.0
    pusher_x_mm: float = 0.0
    pusher_z_mm: float = 0.0
    hstab_le_x_mm: float = 0.0
    hstab_chord_mm: float = 0.0
    vfin_h_mm: float = 0.0
    vfin_chord_root_mm: float = 0.0
    vfin_chord_tip_mm: float = 0.0
    estimated_cg_mac_pct: float = 29.0
    clearances: dict[str, Any] = field(default_factory=dict)
    warnings: list[str] = field(default_factory=list)


# ---------------------------------------------------------------------------
# 2. AIRFOIL LOADER (UIUC .dat + Exact Analytical NACA 4-digit)
# ---------------------------------------------------------------------------

def naca4_upper_lower(code: str, n: int = 44) -> tuple[np.ndarray, np.ndarray]:
    digits = "".join(ch for ch in code if ch.isdigit())
    if len(digits) != 4:
        digits = "2412"
    m = int(digits[0]) / 100.0
    p = int(digits[1]) / 10.0
    t = int(digits[2:]) / 100.0
    beta = np.linspace(0.0, math.pi, n)
    xc = 0.5 * (1.0 - np.cos(beta))
    yt = 5.0 * t * (
        0.2969 * np.sqrt(np.clip(xc, 0.0, 1.0))
        - 0.1260 * xc
        - 0.3516 * xc**2
        + 0.2843 * xc**3
        - 0.1015 * xc**4  # slight open TE for printability
    )
    if m == 0.0 or p == 0.0:
        yc = np.zeros_like(xc)
        dyc = np.zeros_like(xc)
    else:
        yc = np.where(
            xc < p,
            (m / p**2) * (2.0 * p * xc - xc**2),
            (m / (1.0 - p) ** 2) * ((1.0 - 2.0 * p) + 2.0 * p * xc - xc**2),
        )
        dyc = np.where(
            xc < p,
            (2.0 * m / p**2) * (p - xc),
            (2.0 * m / (1.0 - p) ** 2) * (p - xc),
        )
    th = np.arctan(dyc)
    xu = xc - yt * np.sin(th)
    zu = yc + yt * np.cos(th)
    xl = xc + yt * np.sin(th)
    zl = yc - yt * np.cos(th)
    upper = np.column_stack([xu, zu])
    lower = np.column_stack([xl, zl])
    return upper, lower


def load_airfoil_upper_lower(name: str, n_resample: int = 38) -> tuple[np.ndarray, np.ndarray, str]:
    """Loads UIUC Selig .dat from data/airfoils/ if available; else analytical NACA 4-digit."""
    slug = name.lower().replace(" ", "").replace("-", "").replace("_", "")
    candidates = [
        AIRFOIL_DIR / f"{slug}.dat",
        AIRFOIL_DIR / f"{name}.dat",
        Path(name),
    ]
    for path in candidates:
        if path.is_file() and path.suffix.lower() == ".dat":
            try:
                pts = []
                for line in path.read_text(encoding="utf-8", errors="ignore").splitlines():
                    toks = line.strip().split()
                    if len(toks) >= 2:
                        try:
                            pts.append((float(toks[0]), float(toks[1])))
                        except ValueError:
                            continue
                if len(pts) >= 20:
                    arr = np.asarray(pts, dtype=float)
                    # Normalize chord to [0, 1]
                    xmin, xmax = arr[:, 0].min(), arr[:, 0].max()
                    c = max(xmax - xmin, 1e-6)
                    arr[:, 0] = (arr[:, 0] - xmin) / c
                    arr[:, 1] = arr[:, 1] / c
                    le_idx = int(np.argmin(arr[:, 0]))
                    up_raw = arr[: le_idx + 1][::-1]  # LE -> TE
                    lo_raw = arr[le_idx:]  # LE -> TE
                    if len(up_raw) >= 6 and len(lo_raw) >= 6:
                        # Remove duplicate x for interp
                        _, ui = np.unique(up_raw[:, 0], return_index=True)
                        _, li = np.unique(lo_raw[:, 0], return_index=True)
                        up_s = up_raw[np.sort(ui)]
                        lo_s = lo_raw[np.sort(li)]
                        # Sort by x ascending
                        up_s = up_s[np.argsort(up_s[:, 0])]
                        lo_s = lo_s[np.argsort(lo_s[:, 0])]
                        beta = np.linspace(0.0, math.pi, n_resample)
                        xs = 0.5 * (1.0 - np.cos(beta))
                        zu = np.interp(xs, up_s[:, 0], up_s[:, 1])
                        zl = np.interp(xs, lo_s[:, 0], lo_s[:, 1])
                        return np.column_stack([xs, zu]), np.column_stack([xs, zl]), f"UIUC:{path.name}"
            except Exception:
                pass
    up, lo = naca4_upper_lower(slug, n=n_resample)
    return up, lo, f"NACA:{slug}"


def airfoil_section_2d(
    upper: np.ndarray,
    lower: np.ndarray,
    chord: float,
    x_le: float,
    z_ref: float,
    washout_deg: float = 0.0,
    min_te_mm: float = 1.0,
    wall_inset_mm: float = 0.0,
    x_clip_max_frac: float = 1.0,
) -> list[tuple[float, float]]:
    """
    Returns closed 2D airfoil polygon in (X_global, Z_global):
    upper TE -> LE -> lower TE, ensuring printable TE thickness and clean cavity inset.
    Positive washout_deg pitches LE DOWN and TE UP (true aerodynamic washout).
    """
    xs = upper[:, 0]
    zu = upper[:, 1].copy() * chord
    zl = lower[:, 1].copy() * chord
    xu = xs * chord
    xl = xs * chord

    # Enforce finite trailing edge thickness
    te_gap = zu[-1] - zl[-1]
    if te_gap < min_te_mm:
        mid = 0.5 * (zu[-1] + zl[-1])
        half = 0.5 * min_te_mm
        ramp = xs**2
        zu += ramp * ((mid + half) - zu[-1])
        zl += ramp * ((mid - half) - zl[-1])

    if wall_inset_mm > 0.0:
        # Clean robust inner cavity polygon clipped before trailing edge / hinge
        x_hi = min(x_clip_max_frac, 0.96)
        x_lo = max(0.015, (wall_inset_mm * 1.15) / max(chord, 10.0))
        mask = (xs >= x_lo) & (xs <= x_hi)
        if mask.sum() < 8:
            mask = (xs >= 0.05) & (xs <= 0.80)
        xs_c = xs[mask]
        # Vertical shrinkage scaled by local surface slope so perpendicular wall ~ wall_inset_mm
        dzu = np.gradient(zu, xu + 1e-9)
        dzl = np.gradient(zl, xl + 1e-9)
        zu_in = zu[mask] - wall_inset_mm * np.sqrt(1.0 + np.clip(dzu[mask], -2.0, 2.0) ** 2)
        zl_in = zl[mask] + wall_inset_mm * np.sqrt(1.0 + np.clip(dzl[mask], -2.0, 2.0) ** 2)
        # Keep only region where cavity thickness >= 2.2 mm
        thick = zu_in - zl_in
        good = thick >= 2.2
        if good.sum() >= 6:
            xs_c = xs_c[good]
            zu_in = zu_in[good]
            zl_in = zl_in[good]
        else:
            # Fallback generous inner box
            mid = 0.5 * (zu[mask] + zl[mask])
            zu_in = mid + 1.5
            zl_in = mid - 1.5
        xu = xs_c * chord
        xl = xs_c * chord
        zu = zu_in
        zl = zl_in

    # Apply washout rotation around quarter chord (0.25*chord)
    # TE (+dx) goes UP (+dz), LE (-dx) goes DOWN (-dz)
    pivot = 0.25 * chord
    a = math.radians(washout_deg)
    ca, sa = math.cos(a), math.sin(a)

    def rot(x_arr: np.ndarray, z_arr: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        dx = x_arr - pivot
        xr = pivot + dx * ca - z_arr * sa + x_le
        zr = dx * sa + z_arr * ca + z_ref
        return xr, zr

    xur, zur = rot(xu, zu)
    xlr, zlr = rot(xl, zl)

    # Closed loop: upper (TE->LE) then lower (near-LE->TE)
    pts: list[tuple[float, float]] = []
    for i in range(len(xur) - 1, -1, -1):
        pts.append((float(xur[i]), float(zur[i])))
    for i in range(1, len(xlr)):
        pts.append((float(xlr[i]), float(zlr[i])))
    return pts


def airfoil_thick_at(upper: np.ndarray, lower: np.ndarray, chord: float, x_frac: float) -> tuple[float, float, float]:
    zu = float(np.interp(x_frac, upper[:, 0], upper[:, 1])) * chord
    zl = float(np.interp(x_frac, lower[:, 0], lower[:, 1])) * chord
    return 0.5 * (zu + zl), zu - zl, zu


def xz_plane(y: float) -> b3d.Plane:
    """build123d Plane at Y=y where sketch +X = global +X and sketch +Y = global +Z (UP)."""
    return b3d.Plane(origin=(0.0, y, 0.0), x_dir=(1.0, 0.0, 0.0), z_dir=(0.0, -1.0, 0.0))


def yz_plane(x: float) -> b3d.Plane:
    """build123d Plane at X=x where sketch +X = global +Y (right) and sketch +Y = global +Z (UP)."""
    return b3d.Plane(origin=(x, 0.0, 0.0), x_dir=(0.0, 1.0, 0.0), z_dir=(1.0, 0.0, 0.0))


def loft_wires(wires: list[b3d.Wire], ruled: bool = True) -> b3d.Solid:
    return b3d.Solid.make_loft(wires, ruled=ruled)


def make_wing_loft_solid(
    pts0: list[tuple[float, float]],
    y0: float,
    pts1: list[tuple[float, float]],
    y1: float,
) -> b3d.Solid:
    p0 = xz_plane(y0)
    p1 = xz_plane(y1)
    w0 = p0.from_local_coords(b3d.Wire.make_polygon([b3d.Vector(x, z, 0.0) for x, z in pts0], close=True))
    w1 = p1.from_local_coords(b3d.Wire.make_polygon([b3d.Vector(x, z, 0.0) for x, z in pts1], close=True))
    return loft_wires([w0, w1], ruled=True)


def make_wing_face_extrude(pts: list[tuple[float, float]], y0: float, thick: float) -> b3d.Solid:
    pl = xz_plane(y0)
    with b3d.BuildPart() as bp:
        with b3d.BuildSketch(pl):
            b3d.Polygon(*pts, align=None)
        b3d.extrude(amount=-thick)  # plane z_dir=(0,-1,0), so -thick goes toward +Y
    return bp.part


def make_box_xyz(x0: float, x1: float, y0: float, y1: float, z0: float, z1: float) -> b3d.Solid:
    loc = b3d.Location((min(x0, x1), min(y0, y1), min(z0, z1)))
    return loc * b3d.Solid.make_box(abs(x1 - x0), abs(y1 - y0), abs(z1 - z0))


def make_cyl_x(x0: float, x1: float, y: float, z: float, r: float) -> b3d.Solid:
    ln = abs(x1 - x0)
    xs = min(x0, x1)
    return b3d.Location((xs, y, z), (0.0, 90.0, 0.0)) * b3d.Solid.make_cylinder(r, ln)


def make_cyl_y(x: float, y0: float, y1: float, z: float, r: float) -> b3d.Solid:
    ln = abs(y1 - y0)
    ys = min(y0, y1)
    return b3d.Location((x, ys, z), (-90.0, 0.0, 0.0)) * b3d.Solid.make_cylinder(r, ln)


def make_cyl_z(x: float, y: float, z0: float, z1: float, r: float) -> b3d.Solid:
    ln = abs(z1 - z0)
    zs = min(z0, z1)
    return b3d.Location((x, y, zs)) * b3d.Solid.make_cylinder(r, ln)


def safe_cut(base: b3d.Shape, cutter: b3d.Shape) -> b3d.Shape:
    try:
        res = base - cutter
        if isinstance(res, b3d.ShapeList):
            # Keep largest solid if tiny slivers appear
            solids = res.solids()
            return max(solids, key=lambda s: s.volume) if solids else base
        solids = res.solids() if hasattr(res, "solids") else []
        if len(solids) > 1:
            return max(solids, key=lambda s: s.volume)
        return res
    except Exception as exc:
        print(f"  [WARN] Boolean cut fallback skipped: {exc}")
        return base


def safe_fuse(a: b3d.Shape, b: b3d.Shape) -> b3d.Shape:
    try:
        res = a + b
        solids = res.solids() if hasattr(res, "solids") else []
        if len(solids) > 1:
            return max(solids, key=lambda s: s.volume)
        return res
    except Exception as exc:
        print(f"  [WARN] Boolean fuse fallback skipped: {exc}")
        return a


def safe_intersect(a: b3d.Shape, b: b3d.Shape) -> b3d.Shape | None:
    try:
        res = a & b
        solids = res.solids() if hasattr(res, "solids") else []
        if not solids:
            return None
        return max(solids, key=lambda s: s.volume) if len(solids) > 1 else solids[0]
    except Exception:
        return None


def motor_bolt_offsets(pattern: tuple[float, float]) -> list[tuple[float, float]]:
    """Standard cross bolt hole pattern (4 M3 holes centered at origin)."""
    a, b = pattern
    # Standard quad/airplane cross: two opposite pairs at distance a and b
    return [
        (a / 2.0, 0.0),
        (-a / 2.0, 0.0),
        (0.0, b / 2.0),
        (0.0, -b / 2.0),
    ]


# ---------------------------------------------------------------------------
# 3. LAYOUT, CG BALANCE & CLEARANCE SOLVER
# ---------------------------------------------------------------------------

def solve_layout(cfg: AircraftConfig) -> None:
    cr, ct = cfg.root_chord_mm, cfg.tip_chord_mm
    lam = ct / max(cr, 1.0)
    cfg.mac_mm = (2.0 / 3.0) * cr * (1.0 + lam + lam**2) / (1.0 + lam)

    bat_l, bat_w, bat_h = cfg.battery_mm
    pdb_w, pdb_h = cfg.pdb_mm
    wall = cfg.fuse_wall_mm

    # Fuselage cross-section sized genuinely around REAL battery + PDB + FC + rails + side bays!
    min_inner_w = max(bat_w + 30.0, pdb_w + 26.0, 96.0)
    min_inner_h = max(bat_h + 44.0, 92.0)
    cfg.fuse_w_mm = min(192.0, round(min_inner_w + 2.0 * wall, 1))
    cfg.fuse_h_mm = min(188.0, round(min_inner_h + 2.0 * wall, 1))

    # Bed-safe fuselage length split into 3 segments (each <= 224 mm)
    target_lf = max(610.0, min(660.0, 0.41 * cfg.span_mm))
    if target_lf <= 660.0:
        s1 = round(target_lf * 0.33)
        s2 = round(target_lf * 0.335)
        cfg.fuse_len_mm = float(round(target_lf))
        cfg.fuse_splits_mm = [float(s1), float(s1 + s2)]
    else:
        cfg.fuse_len_mm = 660.0
        cfg.fuse_splits_mm = [218.0, 440.0]

    # Wing LE position: place so heavy mid fuselage houses battery forward & avionics aft
    cfg.wing_le_x_mm = float(round(cfg.fuse_splits_mm[0] + 22.0))
    cfg.wing_root_z_mm = round(cfg.fuse_h_mm * 0.50, 1)  # High wing proudly seated on upper saddle!

    # Vertical stack inside fuselage: belly floor -> rails -> battery tray -> avionics deck
    z_bot_inner = -0.5 * cfg.fuse_h_mm + wall
    cfg.bat_z_bot_mm = z_bot_inner + 8.0
    cfg.deck_z_mm = max(cfg.bat_z_bot_mm + bat_h + 6.0, -0.5 * cfg.fuse_h_mm + cfg.fuse_h_mm * 0.56)
    # Ensure deck keeps >= 26 mm headroom for FC + standoffs beneath top saddle
    max_deck_z = 0.5 * cfg.fuse_h_mm - 26.0
    if cfg.deck_z_mm > max_deck_z:
        cfg.fuse_h_mm = min(198.0, round(cfg.fuse_h_mm + (cfg.deck_z_mm - max_deck_z) * 1.4, 1))
        cfg.wing_root_z_mm = round(cfg.fuse_h_mm * 0.50, 1)
        z_bot_inner = -0.5 * cfg.fuse_h_mm + wall
        cfg.bat_z_bot_mm = z_bot_inner + 8.0
        cfg.deck_z_mm = min(cfg.bat_z_bot_mm + bat_h + 6.0, 0.5 * cfg.fuse_h_mm - 28.0)

    # Pusher motor & prop
    cfg.pusher_x_mm = cfg.fuse_len_mm + 46.0  # rear firewall + motor shaft + hub
    cfg.pusher_z_mm = 0.0
    r_pusher = (cfg.pusher_prop_in * 25.4) / 2.0
    r_lift = (cfg.lift_prop_in * 25.4) / 2.0
    boom_r = cfg.boom_od_mm / 2.0

    # Tail boom lateral placement (CRITICAL pusher prop + VTOL lift prop clearance!)
    min_boom_y_pusher = r_pusher + boom_r + 36.0  # target >= 36 mm (> 25 mm hard gate)
    min_boom_y_wing = max(210.0, 0.21 * cfg.span_mm)
    if cfg.mode == "vtol":
        # Must also clear fuselage cheek + 25 mm margin, and opposite lift prop >= 30 mm!
        min_boom_y_vtol = max(
            0.5 * cfg.fuse_w_mm + r_lift + 32.0,
            r_lift + 25.0,
        )
        cfg.boom_y_mm = float(round(max(min_boom_y_pusher, min_boom_y_wing, min_boom_y_vtol)))
        # Keep booms inside 72% of half-span
        max_boom_y = 0.37 * cfg.span_mm
        if cfg.boom_y_mm > max_boom_y:
            cfg.warnings.append(
                f"VTOL boom Y ({cfg.boom_y_mm:.0f} mm) kanat yarim acikliginin %74'unu asiyor; boom dis kisimda konumlandirildi."
            )
    else:
        cfg.boom_y_mm = float(round(max(min_boom_y_pusher, min_boom_y_wing)))

    # Boom Z sits snugly right beneath the wing lower surface at y = boom_y
    wing_z_at_boom = cfg.wing_root_z_mm + cfg.boom_y_mm * math.tan(math.radians(cfg.dihedral_deg))
    cfg.boom_z_mm = round(wing_z_at_boom - 16.0, 1)

    # Empennage dimensions from realistic tail volume ratios (VH ~ 0.45-0.55, VV ~ 0.04)
    wing_te_root = cfg.wing_le_x_mm + cr
    tail_arm = max(2.65 * cfg.mac_mm, 470.0)
    if cfg.mode == "vtol":
        # Guarantee rear lift prop clears wing TE AND H-tail LE AND pusher prop!
        x_rear_vtol_min = wing_te_root + r_lift + 32.0
        cfg.vtol_x_front_mm = float(round(cfg.wing_le_x_mm - r_lift - 32.0))
        cfg.vtol_x_rear_mm = float(round(max(x_rear_vtol_min, cfg.pusher_x_mm - r_lift * 0.45)))
        # Ensure rear lift prop disk does NOT overlap pusher prop axially OR radially
        # If boom_y - r_lift - r_pusher < 25 mm, shift rear lift prop well forward or aft of pusher X
        radial_rear_pusher = math.hypot(cfg.boom_y_mm, cfg.boom_z_mm - cfg.pusher_z_mm) - r_lift - r_pusher
        if radial_rear_pusher < 25.0:
            # Make rear VTOL sit cleanly ahead of pusher prop disk plane (safe axial separation)
            cfg.vtol_x_rear_mm = min(cfg.vtol_x_rear_mm, cfg.pusher_x_mm - r_lift - 28.0)
        cfg.boom_x_front_mm = float(round(cfg.vtol_x_front_mm - 34.0))
        tail_arm = max(tail_arm, (cfg.vtol_x_rear_mm + r_lift + 38.0) - (cfg.wing_le_x_mm + 0.25 * cfg.mac_mm))
    else:
        cfg.boom_x_front_mm = float(round(cfg.wing_le_x_mm + 0.14 * cr))
        cfg.vtol_x_front_mm = 0.0
        cfg.vtol_x_rear_mm = 0.0

    cfg.hstab_chord_mm = float(round(max(115.0, 0.56 * cr)))
    cfg.hstab_le_x_mm = float(round(cfg.wing_le_x_mm + 0.25 * cfg.mac_mm + tail_arm))
    cfg.boom_x_rear_mm = float(round(cfg.hstab_le_x_mm + cfg.hstab_chord_mm * 0.85))
    cfg.vfin_chord_root_mm = float(round(cfg.hstab_chord_mm * 1.12))
    cfg.vfin_chord_tip_mm = float(round(cfg.hstab_chord_mm * 0.65))
    # Keep total vertical fin height (vfin_h + 34 mm bottom tab) comfortably <= 240 mm for 250 mm print bed!
    cfg.vfin_h_mm = float(round(min(204.0, max(140.0, 0.11 * cfg.span_mm))))

    # Avionics X positions (non-overlapping inside fuselage!)
    # Battery tray slides inside nose/mid bay under canopy & front of wing saddle
    bat_min_x = 56.0 + bat_l * 0.5
    bat_max_x = cfg.fuse_splits_mm[1] - 18.0 - bat_l * 0.5
    cfg.fc_x_mm = float(round(max(cfg.wing_le_x_mm + 38.0, cfg.fuse_splits_mm[0] + 50.0)))
    cfg.pdb_x_mm = float(round(cfg.fc_x_mm + 78.0))
    # Ensure PDB stays inside fuse_mid or just ahead of rear split
    if cfg.pdb_x_mm + pdb_w * 0.5 > cfg.fuse_splits_mm[1] - 10.0:
        cfg.pdb_x_mm = float(round(cfg.fuse_splits_mm[1] - 10.0 - pdb_w * 0.5))
        cfg.fc_x_mm = float(round(cfg.pdb_x_mm - 72.0))
    cfg.gps_x_mm = float(round(min(cfg.fuse_len_mm - 115.0, max(wing_te_root + 32.0, cfg.fuse_splits_mm[1] + 45.0))))

    # Solve battery center X to hit CG = 29.0% MAC!
    y_mac = (cfg.span_mm / 6.0) * (1.0 + 2.0 * lam) / (1.0 + lam)
    x_sp_const = cfg.wing_le_x_mm + 0.30 * cr
    le_mac_x = (x_sp_const - 0.30 * cfg.mac_mm) + y_mac * math.tan(math.radians(cfg.sweep_deg))
    target_cg_x = le_mac_x + 0.29 * cfg.mac_mm

    # Component moment estimate (g)
    m_bat = max(420.0, min(1100.0, cfg.mass_kg * 320.0))
    m_cam = 45.0
    m_fuse_f = 135.0
    m_fuse_m = 195.0
    m_fuse_r = 115.0
    m_wing = max(280.0, cfg.mass_kg * 220.0)
    m_av = 115.0
    m_pusher = 175.0
    m_tail = 140.0
    m_vtol = 420.0 if cfg.mode == "vtol" else 0.0
    m_pay = cfg.payload_g * 0.25  # portion inside nose bay (rest near CG)
    m_pay_cg = cfg.payload_g * 0.75

    fixed_items = [
        (m_cam, 28.0),
        (m_pay, 70.0),
        (m_pay_cg, target_cg_x),
        (m_fuse_f, cfg.fuse_splits_mm[0] * 0.55),
        (m_fuse_m, 0.5 * (cfg.fuse_splits_mm[0] + cfg.fuse_splits_mm[1])),
        (m_fuse_r, 0.5 * (cfg.fuse_splits_mm[1] + cfg.fuse_len_mm)),
        (m_wing, cfg.wing_le_x_mm + 0.42 * cr),
        (m_av, 0.5 * (cfg.fc_x_mm + cfg.pdb_x_mm)),
        (m_pusher, cfg.fuse_len_mm + 12.0),
        (m_tail, cfg.hstab_le_x_mm + 0.35 * cfg.hstab_chord_mm),
    ]
    if cfg.mode == "vtol":
        fixed_items.append((m_vtol, 0.5 * (cfg.vtol_x_front_mm + cfg.vtol_x_rear_mm)))

    total_m = m_bat + sum(m for m, _ in fixed_items)
    moment_fixed = sum(m * x for m, x in fixed_items)
    ideal_bat_x = (target_cg_x * total_m - moment_fixed) / m_bat
    cfg.bat_center_x_mm = float(round(np.clip(ideal_bat_x, bat_min_x, max(bat_min_x + 20.0, bat_max_x))))

    real_cg_x = (moment_fixed + m_bat * cfg.bat_center_x_mm) / total_m
    cfg.estimated_cg_mac_pct = round(100.0 * (real_cg_x - le_mac_x) / cfg.mac_mm, 1)

    # Exact 3D Clearance Verification
    pusher_boom_mm = math.hypot(cfg.boom_y_mm, cfg.boom_z_mm - cfg.pusher_z_mm) - boom_r - r_pusher
    clr: dict[str, Any] = {
        "pusher_prop_boom_mm": round(pusher_boom_mm, 1),
        "lift_prop_wing_mm": None,
        "lift_prop_fuse_mm": None,
        "lift_prop_pusher_mm": None,
        "lift_prop_pair_mm": None,
        "lift_prop_tail_mm": None,
    }
    ok = pusher_boom_mm >= 25.0
    if not ok:
        cfg.warnings.append(f"KRITIK: Itici pervane - kuyruk boom boslugu {pusher_boom_mm:.1f} mm < 25 mm!")

    if cfg.mode == "vtol":
        # Local wing LE/TE at y = boom_y (matches wing_station() identically!)
        frac_b = cfg.boom_y_mm / (0.5 * cfg.span_mm)
        c_b = cr + frac_b * (ct - cr)
        le_b = (x_sp_const - 0.30 * c_b) + cfg.boom_y_mm * math.tan(math.radians(cfg.sweep_deg))
        te_b = le_b + c_b
        clr_wing_f = (le_b - cfg.vtol_x_front_mm) - r_lift
        clr_wing_r = (cfg.vtol_x_rear_mm - te_b) - r_lift
        lift_wing_mm = min(clr_wing_f, clr_wing_r)
        lift_fuse_mm = (cfg.boom_y_mm - 0.5 * cfg.fuse_w_mm) - r_lift
        # Distance between rear lift prop disk edge and pusher prop disk (3D axial + radial)
        dx_rp = max(0.0, (cfg.pusher_x_mm - cfg.vtol_x_rear_mm) - r_lift)
        dyz_rp = max(0.0, math.hypot(cfg.boom_y_mm, cfg.boom_z_mm - cfg.pusher_z_mm) - r_lift - r_pusher)
        lift_pusher_mm = math.hypot(dx_rp, dyz_rp) if (dx_rp > 0 and dyz_rp > 0) else max(dx_rp, dyz_rp)
        # Same-side front-rear pair clearance
        lift_pair_mm = min(
            (cfg.vtol_x_rear_mm - cfg.vtol_x_front_mm) - 2.0 * r_lift,
            (2.0 * cfg.boom_y_mm) - 2.0 * r_lift,
        )
        lift_tail_mm = (cfg.hstab_le_x_mm - cfg.vtol_x_rear_mm) - r_lift

        clr.update({
            "lift_prop_wing_mm": round(lift_wing_mm, 1),
            "lift_prop_fuse_mm": round(lift_fuse_mm, 1),
            "lift_prop_pusher_mm": round(lift_pusher_mm, 1),
            "lift_prop_pair_mm": round(lift_pair_mm, 1),
            "lift_prop_tail_mm": round(lift_tail_mm, 1),
        })
        for key, lim, label in [
            ("lift_prop_wing_mm", 18.0, "VTOL pervane-kanat"),
            ("lift_prop_fuse_mm", 20.0, "VTOL pervane-govde"),
            ("lift_prop_pusher_mm", 25.0, "VTOL arka pervane-itici"),
            ("lift_prop_pair_mm", 25.0, "VTOL pervane-pervane"),
            ("lift_prop_tail_mm", 15.0, "VTOL arka pervane-kuyruk"),
        ]:
            if clr[key] < lim:
                ok = False
                cfg.warnings.append(f"KRITIK: {label} boslugu {clr[key]:.1f} mm < {lim:.0f} mm!")

    clr["all_ok"] = ok
    cfg.clearances = clr


# ---------------------------------------------------------------------------
# 4. STREAMLINED HOLLOW FUSELAGE + ALL INTERNAL HARDWARE BAYS
# ---------------------------------------------------------------------------

def superellipse_ring_yz(
    x: float,
    half_w: float,
    z_top: float,
    z_bot: float,
    exp_n: float = 3.2,
    n_pts: int = 44,
) -> b3d.Wire:
    """Flat-bottomed streamlined fuselage station ring in global YZ plane at X=x."""
    pts: list[b3d.Vector] = []
    z_mid = 0.5 * (z_top + z_bot)
    hz_t = max(z_top - z_mid, 1.0)
    hz_b = max(z_mid - z_bot, 1.0)
    hw = max(half_w, 1.0)
    for i in range(n_pts):
        th = 2.0 * math.pi * i / n_pts
        ct, st = math.cos(th), math.sin(th)
        p = 2.0 / exp_n
        y = hw * math.copysign(abs(ct) ** p, ct)
        hz = hz_t if st >= 0.0 else hz_b
        # Slight flatter bottom for battery tray / skid stability
        pb = p if st >= 0.0 else (2.0 / (exp_n + 0.8))
        z = z_mid + hz * math.copysign(abs(st) ** pb, st)
        pts.append(b3d.Vector(x, y, z))
    return b3d.Wire.make_polygon(pts, close=True)


def fuse_profile_dims(cfg: AircraftConfig, x: float) -> tuple[float, float, float, float]:
    """Returns (half_w, z_top, z_bot, super_exp) at station X in [0, fuse_len]."""
    u = float(np.clip(x / cfg.fuse_len_mm, 0.0, 1.0))
    hw_max = 0.5 * cfg.fuse_w_mm
    zt_max = 0.5 * cfg.fuse_h_mm
    zb_max = -0.5 * cfg.fuse_h_mm
    r_aft = max(34.0, 0.5 * max(cfg.pusher_mount_mm) + 18.0)

    # Smooth nose swell -> flat spacious cabin -> sleek tail taper
    if u < 0.06:
        t = u / 0.06
        s = math.sin(0.5 * math.pi * t)
        hw = 23.0 + (hw_max * 0.62 - 23.0) * s
        zt = 21.0 + (zt_max * 0.65 - 21.0) * s
        zb = -23.0 + (zb_max * 0.68 - (-23.0)) * s
        exp_n = 3.6 - 0.3 * s
    elif u < 0.24:
        t = (u - 0.06) / 0.18
        s = 0.5 - 0.5 * math.cos(math.pi * t)
        hw = hw_max * 0.62 + (hw_max - hw_max * 0.62) * s
        zt = zt_max * 0.65 + (zt_max - zt_max * 0.65) * s
        zb = zb_max * 0.68 + (zb_max - zb_max * 0.68) * s
        exp_n = 3.3 + 0.4 * s
    elif u < 0.66:
        hw = hw_max
        zt = zt_max
        zb = zb_max
        exp_n = 3.7
    else:
        t = (u - 0.66) / 0.34
        s = 0.5 - 0.5 * math.cos(math.pi * t)
        hw = hw_max + (r_aft - hw_max) * s
        zt = zt_max + (r_aft - zt_max) * s
        zb = zb_max + (-r_aft - zb_max) * s
        exp_n = 3.7 - 1.5 * s  # transitions smoothly to circular pusher motor mount!
    return hw, zt, zb, exp_n


def build_fuselage_and_internals(
    cfg: AircraftConfig,
) -> tuple[dict[str, tuple[b3d.Shape, str]], dict[str, b3d.Shape]]:
    """
    Returns (printable_parts: {name: (solid, material)}, ref_solids: {name: solid}).
    """
    lf = cfg.fuse_len_mm
    wall = cfg.fuse_wall_mm
    s1, s2 = cfg.fuse_splits_mm
    bat_l, bat_w, bat_h = cfg.battery_mm
    pdb_w, pdb_h = cfg.pdb_mm
    pdb_sx, pdb_sy = cfg.pdb_standoff_mm

    # Outer & inner lofted fuselage
    xs = sorted(set(
        list(np.linspace(0.0, lf, 19))
        + [s1, s2, cfg.wing_le_x_mm, cfg.wing_le_x_mm + cfg.root_chord_mm, lf - 12.0]
    ))
    outer_wires = [superellipse_ring_yz(x, *fuse_profile_dims(cfg, x)) for x in xs]
    fuse_outer = loft_wires(outer_wires, ruled=True)

    inner_xs = sorted(set(list(np.linspace(wall + 0.5, lf - 8.5, 17)) + [s1, s2]))
    inner_wires = []
    for x in inner_xs:
        hw, zt, zb, en = fuse_profile_dims(cfg, x)
        inner_wires.append(superellipse_ring_yz(x, hw - wall, zt - wall, zb + wall, en))
    fuse_inner = loft_wires(inner_wires, ruled=True)

    shell = safe_cut(fuse_outer, fuse_inner)

    # --- Internal Structural Bulkheads (3.0 mm thick with generous weight-saving arches!) ---
    bulkhead_xs = [44.0, s1 + 14.0, s2 - 14.0, lf - 84.0]
    for bx in bulkhead_xs:
        hw, zt, zb, en = fuse_profile_dims(cfg, bx)
        bh = loft_wires([
            superellipse_ring_yz(bx - 1.5, hw - wall + 0.8, zt - wall + 0.8, zb + wall - 0.8, en),
            superellipse_ring_yz(bx + 1.5, hw - wall + 0.8, zt - wall + 0.8, zb + wall - 0.8, en),
        ], ruled=True)
        # Cut central pass-through arch for airflow, battery slide, and wiring!
        arch_w = max(bat_w + 12.0, hw * 1.15) if bx < s2 else max(38.0, hw * 1.0)
        arch_z0 = zb + wall + 12.0 if bx < s2 else zb + wall + 10.0
        arch_z1 = zt - wall - 14.0
        bh = safe_cut(bh, make_box_xyz(bx - 4.0, bx + 4.0, -arch_w / 2.0, arch_w / 2.0, arch_z0, arch_z1))
        shell = safe_fuse(shell, bh)

    # --- Nose 19x19 mm FPV/EO Camera Bay + Flat Front Lens Port ---
    # Cut flat front port (21x21 mm lens opening) through nose face
    shell = safe_cut(shell, make_box_xyz(-4.0, 20.0, -10.5, 10.5, -10.5, 10.5))
    # Internal camera U-bracket plates at y = +-11.2 mm (19.5 mm inner gap for 19x19 camera!)
    for side in (-1.0, 1.0):
        yc = side * 11.4
        brk = make_box_xyz(wall + 0.5, 36.0, yc - 1.8, yc + 1.8, -13.0, 13.0)
        # M2 mounting screw hole (dia 2.2 mm)
        brk = safe_cut(brk, make_cyl_y(20.0, yc - 4.0, yc + 4.0, 0.0, 1.1))
        shell = safe_fuse(shell, brk)
    # Camera bay bottom floor shelf
    shell = safe_fuse(shell, make_box_xyz(wall, 42.0, -16.0, 16.0, -14.5, -11.0))

    # --- NACA / Ramped Side Cooling Air Intake Vents (fuse_front) ---
    for side in (-1.0, 1.0):
        # Twin angled cheek intakes
        for iz in (-14.0, 6.0):
            hw_i, _, _, _ = fuse_profile_dims(cfg, 88.0)
            y_in = side * (hw_i - 14.0)
            y_out = side * (hw_i + 12.0)
            vent = make_box_xyz(68.0, 118.0, min(y_in, y_out), max(y_in, y_out), iz - 4.5, iz + 4.5)
            shell = safe_cut(shell, vent)
            # NACA scoop lip ramp just inside
            scoop_y = side * (hw_i - wall - 1.0)
            shell = safe_fuse(shell, make_box_xyz(64.0, 69.0, scoop_y - 2.0, scoop_y + 2.0, iz - 5.5, iz + 5.5))

    # --- Rear Exhaust Cooling Louver Slots (fuse_rear, ahead of firewall) ---
    for side in (-1.0, 1.0):
        for lx in (lf - 135.0, lf - 112.0, lf - 89.0):
            hw_e, _, _, _ = fuse_profile_dims(cfg, lx)
            y_in = side * (hw_e - 18.0)
            y_out = side * (hw_e + 12.0)
            slot = make_box_xyz(lx, lx + 12.0, min(y_in, y_out), max(y_in, y_out), -14.0, 16.0)
            shell = safe_cut(shell, slot)

    # --- Internal Cable Routing Channels (Left & Right lower chines) ---
    ch_z = -0.5 * cfg.fuse_h_mm + wall + 5.0
    for side in (-1.0, 1.0):
        hw_mid, _, _, _ = fuse_profile_dims(cfg, s1 + 40.0)
        ch_y = side * (hw_mid - wall - 5.5)
        guide = make_box_xyz(50.0, lf - 55.0, ch_y - 4.5, ch_y + 4.5, ch_z - 3.5, ch_z + 3.5)
        bore = make_cyl_x(46.0, lf - 50.0, ch_y, ch_z, 3.0)
        guide = safe_cut(guide, bore)
        shell = safe_fuse(shell, guide)

    # --- Internal Sliding Battery Guide Rails (fuse_front + fuse_mid) ---
    rail_x0 = 52.0
    rail_x1 = min(s2 - 18.0, cfg.bat_center_x_mm + bat_l * 0.5 + 48.0)
    tray_w = bat_w + 10.0  # strap wings
    rail_clear = 0.45
    rail_inner_y = 0.5 * tray_w + rail_clear
    for side in (-1.0, 1.0):
        ry0 = side * rail_inner_y
        ry1 = side * (rail_inner_y + 7.5)
        # Bottom L-ledge supporting sliding tray
        ledge = make_box_xyz(rail_x0, rail_x1, min(ry0, ry1), max(ry0, ry1), cfg.bat_z_bot_mm - 4.0, cfg.bat_z_bot_mm)
        # Upper retention lip
        lip = make_box_xyz(rail_x0, rail_x1, min(side * (rail_inner_y + 3.0), ry1), max(side * (rail_inner_y + 3.0), ry1), cfg.bat_z_bot_mm + 4.2, cfg.bat_z_bot_mm + 7.5)
        shell = safe_fuse(shell, ledge)
        shell = safe_fuse(shell, lip)

    # --- Avionics Deck with M3 Brass-Insert Standoffs (FC 30.5x30.5 + 20x20, PDB 65x45) ---
    deck_x0 = cfg.fc_x_mm - 26.0
    deck_x1 = min(s2 - 10.0, cfg.pdb_x_mm + pdb_w * 0.5 + 10.0)
    hw_d, _, _, _ = fuse_profile_dims(cfg, cfg.fc_x_mm)
    deck_hw = hw_d - wall - 1.5
    deck = make_box_xyz(deck_x0, deck_x1, -deck_hw, deck_hw, cfg.deck_z_mm - 3.0, cfg.deck_z_mm)
    # Wire pass-through slots on deck sides (kept off Y=0 so cutaway clearly shows solid deck web)
    deck = safe_cut(deck, make_box_xyz(deck_x0 + 8.0, deck_x0 + 22.0, 22.0, 34.0, cfg.deck_z_mm - 5.0, cfg.deck_z_mm + 2.0))
    deck = safe_cut(deck, make_box_xyz(deck_x0 + 8.0, deck_x0 + 22.0, -34.0, -22.0, cfg.deck_z_mm - 5.0, cfg.deck_z_mm + 2.0))
    deck = safe_cut(deck, make_box_xyz(deck_x1 - 22.0, deck_x1 - 8.0, 22.0, 34.0, cfg.deck_z_mm - 5.0, cfg.deck_z_mm + 2.0))
    deck = safe_cut(deck, make_box_xyz(deck_x1 - 22.0, deck_x1 - 8.0, -34.0, -22.0, cfg.deck_z_mm - 5.0, cfg.deck_z_mm + 2.0))
    # M3 heat-set insert bosses (OD 6.8 mm, bore ID 4.2 mm for M3 brass insert!)
    boss_coords: list[tuple[float, float]] = []
    for dx in (-15.25, 15.25):
        for dy in (-15.25, 15.25):
            boss_coords.append((cfg.fc_x_mm + dx, dy))
    for dx in (-10.0, 10.0):
        for dy in (-10.0, 10.0):
            boss_coords.append((cfg.fc_x_mm + dx, dy))
    for dx in (-0.5 * pdb_sx, 0.5 * pdb_sx):
        for dy in (-0.5 * pdb_sy, 0.5 * pdb_sy):
            boss_coords.append((cfg.pdb_x_mm + dx, dy))
    for bx, by in boss_coords:
        deck = safe_fuse(deck, make_cyl_z(bx, by, cfg.deck_z_mm - 0.5, cfg.deck_z_mm + 5.5, 3.4))
    for bx, by in boss_coords:
        deck = safe_cut(deck, make_cyl_z(bx, by, cfg.deck_z_mm - 2.0, cfg.deck_z_mm + 7.5, 2.1))
    shell = safe_fuse(shell, deck)

    # --- Side ELRS (Port -Y) & VTX (Starboard +Y) Bays with Antenna Pass-Through Holes ---
    bay_x0 = max(s1 + 20.0, cfg.fc_x_mm - 20.0)
    bay_x1 = min(s2 - 22.0, cfg.fc_x_mm + 68.0)
    for side in (-1.0, 1.0):
        hw_b, _, _, _ = fuse_profile_dims(cfg, 0.5 * (bay_x0 + bay_x1))
        by_in = side * (hw_b - wall - 14.0)
        by_out = side * (hw_b - wall + 0.5)
        bay_shelf = make_box_xyz(bay_x0, bay_x1, min(by_in, by_out), max(by_in, by_out), cfg.deck_z_mm + 8.0, cfg.deck_z_mm + 11.0)
        # Side retention ribs forming pocket
        bay_f = make_box_xyz(bay_x0, bay_x0 + 2.5, min(by_in, by_out), max(by_in, by_out), cfg.deck_z_mm + 8.0, cfg.deck_z_mm + 22.0)
        bay_r = make_box_xyz(bay_x1 - 2.5, bay_x1, min(by_in, by_out), max(by_in, by_out), cfg.deck_z_mm + 8.0, cfg.deck_z_mm + 22.0)
        shell = safe_fuse(shell, bay_shelf)
        shell = safe_fuse(shell, bay_f)
        shell = safe_fuse(shell, bay_r)
        # Ø6.5 mm SMA / ELRS antenna pass-through hole through fuselage cheek!
        shell = safe_cut(
            shell,
            make_cyl_y(0.5 * (bay_x0 + bay_x1), side * (hw_b - 18.0), side * (hw_b + 12.0), cfg.deck_z_mm + 17.0, 3.25),
        )

    # --- Top Flat GPS Recess (aft of wing TE on fuse_rear dorsal spine) ---
    _, zt_gps, _, _ = fuse_profile_dims(cfg, cfg.gps_x_mm)
    gps_pad = make_box_xyz(cfg.gps_x_mm - 23.0, cfg.gps_x_mm + 23.0, -23.0, 23.0, zt_gps - 9.0, zt_gps + 2.0)
    shell = safe_fuse(shell, gps_pad)
    # Recessed flat 38x38 mm pocket (3.5 mm deep) + center cable drop hole
    shell = safe_cut(shell, make_box_xyz(cfg.gps_x_mm - 19.0, cfg.gps_x_mm + 19.0, -19.0, 19.0, zt_gps - 1.8, zt_gps + 8.0))
    shell = safe_cut(shell, make_cyl_z(cfg.gps_x_mm, 0.0, zt_gps - 18.0, zt_gps + 4.0, 4.5))

    # --- Wing Carry-Through Saddle & Dual CF Spar Pass-Through Holes ---
    saddle_x0 = cfg.wing_le_x_mm - 6.0
    saddle_x1 = cfg.wing_le_x_mm + cfg.root_chord_mm + 6.0
    hw_w, zt_w, _, _ = fuse_profile_dims(cfg, cfg.wing_le_x_mm + 0.3 * cfg.root_chord_mm)
    saddle = make_box_xyz(saddle_x0, saddle_x1, -(hw_w - 2.0), (hw_w - 2.0), zt_w - 10.0, cfg.wing_root_z_mm + 8.5)
    # Hollow interior of saddle so avionics bay remains open & light
    saddle_core = make_box_xyz(saddle_x0 + 10.0, saddle_x1 - 10.0, -(hw_w - 9.0), (hw_w - 9.0), zt_w - 18.0, cfg.wing_root_z_mm - 2.5)
    saddle = safe_cut(saddle, saddle_core)
    shell = safe_fuse(shell, saddle)
    # Main & secondary spar carry-through bores (OD + 0.3 mm), centered cleanly inside saddle height
    main_sp_x = cfg.wing_le_x_mm + 0.30 * cfg.root_chord_mm
    sec_sp_x = cfg.wing_le_x_mm + 0.58 * cfg.root_chord_mm
    shell = safe_cut(shell, make_cyl_y(main_sp_x, -(hw_w + 15.0), hw_w + 15.0, cfg.wing_root_z_mm + 3.2, 0.5 * (cfg.main_spar_od_mm + cfg.spar_clearance_mm)))
    shell = safe_cut(shell, make_cyl_y(sec_sp_x, -(hw_w + 15.0), hw_w + 15.0, cfg.wing_root_z_mm + 3.0, 0.5 * (cfg.sec_spar_od_mm + cfg.spar_clearance_mm)))
    # Wing root servo harness pass-through ports (L/R), cleanly below saddle top face (no tangent edge!)
    for side in (-1.0, 1.0):
        shell = safe_cut(shell, make_cyl_y(cfg.wing_le_x_mm + 0.44 * cfg.root_chord_mm, side * (hw_w - 16.0), side * (hw_w + 14.0), cfg.wing_root_z_mm + 1.2, 4.2))

    # --- Canopy Hatch Cutout with Inner Lip & 4x Magnetic Latch Bosses (on fuse_front) ---
    can_x0 = 56.0
    can_x1 = s1 - 12.0
    hw_can, zt_can, _, _ = fuse_profile_dims(cfg, 0.5 * (can_x0 + can_x1))
    can_hw = max(28.0, hw_can * 0.62)
    can_z_cut = zt_can * 0.48
    can_cutter = make_box_xyz(can_x0, can_x1, -can_hw, can_hw, can_z_cut, zt_can + 30.0)
    canopy_hatch = safe_intersect(shell, can_cutter)
    shell = safe_cut(shell, can_cutter)

    # Inner magnet bosses on fuselage canopy opening + matching tabs on hatch!
    mag_pts = [(can_x0 + 6.0, -can_hw + 5.0), (can_x0 + 6.0, can_hw - 5.0), (can_x1 - 6.0, -can_hw + 5.0), (can_x1 - 6.0, can_hw - 5.0)]
    for mx, my in mag_pts:
        # Boss on fuselage rim
        boss = make_cyl_z(mx, my, can_z_cut - 7.5, can_z_cut, 5.5)
        boss = safe_cut(boss, make_cyl_z(mx, my, can_z_cut - 3.4, can_z_cut + 1.0, 2.7))  # 5x3 mm magnet pocket!
        shell = safe_fuse(shell, boss)
        # Matching boss on hatch underside
        if canopy_hatch is not None:
            hb = make_cyl_z(mx, my, can_z_cut, can_z_cut + 5.5, 5.5)
            hb = safe_cut(hb, make_cyl_z(mx, my, can_z_cut - 1.0, can_z_cut + 3.4, 2.7))
            canopy_hatch = safe_fuse(canopy_hatch, hb)
    # Canopy front lip tongue so it slides under nose fairing
    if canopy_hatch is not None:
        canopy_hatch = safe_fuse(canopy_hatch, make_box_xyz(can_x0 - 8.0, can_x0 + 4.0, -14.0, 14.0, can_z_cut - 2.0, can_z_cut + 1.5))

    # --- Rear Firewall Mounting Rebate + Separate PETG Firewall Plate ---
    fw_x0 = lf - 8.5
    fw_x1 = lf - 0.5
    hw_fw, zt_fw, zb_fw, en_fw = fuse_profile_dims(cfg, fw_x0)
    fw_r = min(hw_fw, abs(zt_fw), abs(zb_fw)) - 1.5
    # 4 perimeter M3 insert bosses on fuse_rear inside rebate
    fw_mount_pts = [(0.0, fw_r - 8.0), (0.0, -(fw_r - 8.0)), (fw_r - 8.0, 0.0), (-(fw_r - 8.0), 0.0)]
    for my, mz in fw_mount_pts:
        mb = make_cyl_x(fw_x0 - 12.0, fw_x0 + 0.5, my, mz, 5.5)
        mb = safe_cut(mb, make_cyl_x(fw_x0 - 9.0, fw_x0 + 2.0, my, mz, 2.1))
        shell = safe_fuse(shell, mb)

    firewall_petg = loft_wires([
        superellipse_ring_yz(fw_x0, hw_fw - 1.2, zt_fw - 1.2, zb_fw + 1.2, en_fw),
        superellipse_ring_yz(fw_x1, hw_fw - 1.2, zt_fw - 1.2, zb_fw + 1.2, en_fw),
    ], ruled=True)
    # Center motor shaft / circlip hole (dia 10 mm)
    firewall_petg = safe_cut(firewall_petg, make_cyl_x(fw_x0 - 2.0, fw_x1 + 2.0, 0.0, 0.0, 5.0))
    # Real M3 motor bolt pattern
    for my, mz in motor_bolt_offsets(cfg.pusher_mount_mm):
        firewall_petg = safe_cut(firewall_petg, make_cyl_x(fw_x0 - 2.0, fw_x1 + 2.0, my, mz, 1.7))
    # 4x radial motor cooling slots
    for ang in (45.0, 135.0, 225.0, 315.0):
        ar = math.radians(ang)
        sy = 16.5 * math.cos(ar)
        sz = 16.5 * math.sin(ar)
        firewall_petg = safe_cut(firewall_petg, make_cyl_x(fw_x0 - 2.0, fw_x1 + 2.0, sy, sz, 3.6))
    # Perimeter M3 mounting screw holes matching fuse_rear bosses
    for my, mz in fw_mount_pts:
        firewall_petg = safe_cut(firewall_petg, make_cyl_x(fw_x0 - 2.0, fw_x1 + 2.0, my, mz, 1.7))

    # --- Split Fuselage into 3 Bed-Safe Sections (with CF alignment pin bosses!) ---
    big = 300.0
    fuse_front = safe_intersect(shell, make_box_xyz(-10.0, s1, -big, big, -big, big))
    fuse_mid = safe_intersect(shell, make_box_xyz(s1, s2, -big, big, -big, big))
    fuse_rear = safe_intersect(shell, make_box_xyz(s2, lf + 10.0, -big, big, -big, big))

    # Add Ø4.3 mm alignment dowel pin bosses across splits s1 and s2
    for sx, left_p, right_p in [(s1, fuse_front, fuse_mid), (s2, fuse_mid, fuse_rear)]:
        if left_p is None or right_p is None:
            continue
        hw_s, _, _, _ = fuse_profile_dims(cfg, sx)
        pin_locs = [(hw_s - wall - 5.0, -14.0), (-(hw_s - wall - 5.0), -14.0)]
        for py, pz in pin_locs:
            bl = safe_cut(make_cyl_x(sx - 11.0, sx, py, pz, 4.5), make_cyl_x(sx - 9.0, sx + 1.0, py, pz, 2.15))
            br = safe_cut(make_cyl_x(sx, sx + 11.0, py, pz, 4.5), make_cyl_x(sx - 1.0, sx + 9.0, py, pz, 2.15))
            if sx == s1:
                fuse_front = safe_fuse(fuse_front, bl)
                fuse_mid = safe_fuse(fuse_mid, br)
            else:
                fuse_mid = safe_fuse(fuse_mid, bl)
                fuse_rear = safe_fuse(fuse_rear, br)

    # --- Separate Sliding Battery Tray (battery_tray_PETG) ---
    tr_x0 = cfg.bat_center_x_mm - bat_l * 0.5 - 6.0
    tr_x1 = cfg.bat_center_x_mm + bat_l * 0.5 + 6.0
    tr_hw = 0.5 * tray_w
    tr_z0 = cfg.bat_z_bot_mm + 0.3
    tray = make_box_xyz(tr_x0, tr_x1, -tr_hw, tr_hw, tr_z0, tr_z0 + 3.6)
    # Front & rear battery stop lips
    tray = safe_fuse(tray, make_box_xyz(tr_x0, tr_x0 + 3.5, -0.5 * bat_w, 0.5 * bat_w, tr_z0 + 3.2, tr_z0 + 13.0))
    tray = safe_fuse(tray, make_box_xyz(tr_x1 - 3.5, tr_x1, -0.5 * bat_w, 0.5 * bat_w, tr_z0 + 3.2, tr_z0 + 13.0))
    # 2x Velcro strap slots (22x4 mm) on both sides + lightening windows!
    for sx_off in (-0.28 * bat_l, 0.28 * bat_l):
        sx = cfg.bat_center_x_mm + sx_off
        for side in (-1.0, 1.0):
            tray = safe_cut(tray, make_box_xyz(sx - 11.0, sx + 11.0, side * (0.5 * bat_w + 1.0) - 2.0, side * (0.5 * bat_w + 1.0) + 2.0, tr_z0 - 2.0, tr_z0 + 6.0))
    # Center lightening windows
    for lx in (-0.26 * bat_l, 0.0, 0.26 * bat_l):
        tray = safe_cut(tray, make_box_xyz(cfg.bat_center_x_mm + lx - 12.0, cfg.bat_center_x_mm + lx + 12.0, -0.30 * bat_w, 0.30 * bat_w, tr_z0 - 2.0, tr_z0 + 6.0))
    # Rail CG locking pin holes along outer wing edges
    for side in (-1.0, 1.0):
        for px in (cfg.bat_center_x_mm - 30.0, cfg.bat_center_x_mm, cfg.bat_center_x_mm + 30.0):
            tray = safe_cut(tray, make_cyl_z(px, side * (tr_hw - 2.5), tr_z0 - 2.0, tr_z0 + 6.0, 1.65))

    printable: dict[str, tuple[b3d.Shape, str]] = {
        "fuse_front": (fuse_front, "LW-PLA"),
        "fuse_mid": (fuse_mid, "LW-PLA"),
        "fuse_rear": (fuse_rear, "LW-PLA"),
        "battery_tray_PETG": (tray, "PETG"),
        "firewall_PETG": (firewall_petg, "PETG"),
    }
    if canopy_hatch is not None:
        printable["canopy_hatch"] = (canopy_hatch, "LW-PLA")

    # Reference Non-Printed Hardware Solids
    refs: dict[str, b3d.Shape] = {
        "ref_battery": make_box_xyz(
            cfg.bat_center_x_mm - bat_l * 0.5, cfg.bat_center_x_mm + bat_l * 0.5,
            -bat_w * 0.5, bat_w * 0.5,
            tr_z0 + 3.6, tr_z0 + 3.6 + bat_h,
        ),
        "ref_fc": make_box_xyz(cfg.fc_x_mm - 18.0, cfg.fc_x_mm + 18.0, -18.0, 18.0, cfg.deck_z_mm + 5.5, cfg.deck_z_mm + 16.5),
        "ref_pdb": make_box_xyz(
            cfg.pdb_x_mm - pdb_w * 0.5, cfg.pdb_x_mm + pdb_w * 0.5,
            -pdb_h * 0.5, pdb_h * 0.5,
            cfg.deck_z_mm + 5.5, cfg.deck_z_mm + 12.5,
        ),
        "ref_camera": safe_fuse(
            make_box_xyz(12.0, 31.0, -9.5, 9.5, -9.5, 9.5),
            make_cyl_x(-2.0, 13.0, 0.0, 0.0, 7.0),
        ),
        "ref_gps": make_cyl_z(cfg.gps_x_mm, 0.0, zt_gps - 1.5, zt_gps + 7.5, 17.5),
        "ref_pusher_motor": make_cyl_x(lf + 1.0, lf + 34.0, 0.0, 0.0, 17.5),
        "ref_pusher_prop": make_cyl_x(cfg.pusher_x_mm - 1.5, cfg.pusher_x_mm + 1.5, 0.0, 0.0, 0.5 * cfg.pusher_prop_in * 25.4),
    }
    return printable, refs


# ---------------------------------------------------------------------------
# 5. REAL RIBBED HIGH WING (Lightening Holes, Dual Spar Sleeves, Ailerons)
# ---------------------------------------------------------------------------

def wing_station(
    cfg: AircraftConfig,
    up_r: np.ndarray, lo_r: np.ndarray,
    up_t: np.ndarray, lo_t: np.ndarray,
    y: float,
) -> tuple[np.ndarray, np.ndarray, float, float, float, float]:
    """Interpolates airfoil shape, chord, LE_x, z_ref, washout at spanwise y >= 0.
    Aligns quarter/30%-chord spar line strictly along constant global X when sweep_deg == 0
    so straight carbon spar tubes remain cleanly centered from fuselage saddle to wingtip!
    """
    half = 0.5 * cfg.span_mm
    f = float(np.clip(y / half, 0.0, 1.0))
    up = (1.0 - f) * up_r + f * up_t
    lo = (1.0 - f) * lo_r + f * lo_t
    chord = cfg.root_chord_mm + f * (cfg.tip_chord_mm - cfg.root_chord_mm)
    # Keep 30% chord spar line strictly straight when sweep_deg == 0 (real RC/UAV wing geometry!)
    x_spar_const = cfg.wing_le_x_mm + 0.30 * cfg.root_chord_mm
    x_le = (x_spar_const - 0.30 * chord) + y * math.tan(math.radians(cfg.sweep_deg))
    z_ref = cfg.wing_root_z_mm + y * math.tan(math.radians(cfg.dihedral_deg))
    wash = f * cfg.washout_deg
    return up, lo, chord, x_le, z_ref, wash


def build_wing_and_ailerons(
    cfg: AircraftConfig,
    up_r: np.ndarray, lo_r: np.ndarray,
    up_t: np.ndarray, lo_t: np.ndarray,
) -> tuple[dict[str, tuple[b3d.Shape, str]], dict[str, b3d.Shape]]:
    printable: dict[str, tuple[b3d.Shape, str]] = {}
    refs: dict[str, b3d.Shape] = {}

    half_span = 0.5 * cfg.span_mm
    # Start wing panels cleanly right outside fuselage saddle cheek
    y_root = max(0.5 * cfg.fuse_w_mm - 3.0, 56.0)
    panel_span = half_span - y_root
    n_segs = max(2, math.ceil(panel_span / 210.0))  # guarantees bed-safe <= 210 mm spanwise length!
    seg_edges = np.linspace(y_root, half_span, n_segs + 1)

    y_ail_start = y_root + 0.44 * panel_span
    y_ail_end = half_span - 0.06 * panel_span
    hinge_frac = 0.76
    servo_y = max(y_root + 45.0, y_ail_start - 18.0)

    # Fixed straight spar & wire tunnel X/Z positions centered strictly on airfoil camber line!
    x_main_sp = cfg.wing_le_x_mm + 0.30 * cfg.root_chord_mm
    x_sec_sp = cfg.wing_le_x_mm + 0.58 * cfg.root_chord_mm
    x_wire_sp = cfg.wing_le_x_mm + 0.44 * cfg.root_chord_mm
    main_r_in = 0.5 * (cfg.main_spar_od_mm + cfg.spar_clearance_mm)
    sec_r_in = 0.5 * (cfg.sec_spar_od_mm + cfg.spar_clearance_mm)
    main_r_out = main_r_in + 1.7
    sec_r_out = sec_r_in + 1.4
    wire_r_in = 3.6
    wire_r_out = 4.9

    # Real camber-line height at y_root so sleeves stay centered cleanly inside top & bottom hollow skins!
    _, _, c_r0, _, z_r0, _ = wing_station(cfg, up_r, lo_r, up_t, lo_t, y_root)
    zm_m0, _, _ = airfoil_thick_at(up_r, lo_r, c_r0, 0.30)
    zm_s0, _, _ = airfoil_thick_at(up_r, lo_r, c_r0, 0.58)
    zm_w0, _, _ = airfoil_thick_at(up_r, lo_r, c_r0, 0.44)
    z_sp_m_global = z_r0 + zm_m0 * 0.72  # accounts slightly for washout taper outward
    z_sp_s_global = z_r0 + zm_s0 * 0.78
    z_wire_global = z_r0 + zm_w0 * 0.76

    def build_half_side(side_tag: str, sign: float) -> None:
        nonlocal printable
        for idx in range(n_segs):
            y0 = float(seg_edges[idx])
            y1 = float(seg_edges[idx + 1])
            seg_len = y1 - y0
            up0, lo0, c0, le0, z0, w0 = wing_station(cfg, up_r, lo_r, up_t, lo_t, y0)
            up1, lo1, c1, le1, z1, w1 = wing_station(cfg, up_r, lo_r, up_t, lo_t, y1)

            pts0 = airfoil_section_2d(up0, lo0, c0, le0, z0, w0, min_te_mm=1.2)
            pts1 = airfoil_section_2d(up1, lo1, c1, le1, z1, w1, min_te_mm=1.2)
            seg = make_wing_loft_solid(pts0, y0, pts1, y1)

            # Determine bay layout with internal ribs every ~48 mm (+ end ribs!)
            n_bays = max(2, int(round(seg_len / cfg.rib_spacing_mm)))
            rib_t = cfg.rib_thick_mm
            bay_len = (seg_len - (n_bays + 1) * rib_t) / n_bays
            for b in range(n_bays):
                yb0 = y0 + rib_t + b * (bay_len + rib_t)
                yb1 = yb0 + bay_len
                if yb1 <= yb0 + 1.0:
                    continue
                up_a, lo_a, c_a, le_a, z_a, w_a = wing_station(cfg, up_r, lo_r, up_t, lo_t, yb0)
                up_b, lo_b, c_b, le_b, z_b, w_b = wing_station(cfg, up_r, lo_r, up_t, lo_t, yb1)
                in_a = airfoil_section_2d(up_a, lo_a, c_a, le_a, z_a, w_a, wall_inset_mm=cfg.wing_wall_mm, x_clip_max_frac=hinge_frac - 0.04)
                in_b = airfoil_section_2d(up_b, lo_b, c_b, le_b, z_b, w_b, wall_inset_mm=cfg.wing_wall_mm, x_clip_max_frac=hinge_frac - 0.04)
                bay_cav = make_wing_loft_solid(in_a, yb0, in_b, yb1)
                seg = safe_cut(seg, bay_cav)

            # Punch REAL lightening holes through INTERNAL ribs ONLY, strictly avoiding spar & wire sleeves!
            if n_bays >= 2:
                ym = 0.5 * (y0 + y1)
                up_m, lo_m, c_m, le_m, z_m, _ = wing_station(cfg, up_r, lo_r, up_t, lo_t, ym)
                lh_y0 = y0 + rib_t + 0.8
                lh_y1 = y1 - rib_t - 0.8
                keepout = [
                    (x_main_sp, main_r_out + 3.2),
                    (x_sec_sp, sec_r_out + 3.2),
                    (x_wire_sp, wire_r_out + 3.0),
                ]
                for xf, rad_f in [(0.15, 0.24), (0.68, 0.20)]:
                    hx = le_m + xf * c_m
                    zm_loc, th_loc, _ = airfoil_thick_at(up_m, lo_m, c_m, xf)
                    r_hole = min(rad_f * th_loc, 0.5 * th_loc - 3.8)
                    for kx, kr in keepout:
                        r_hole = min(r_hole, abs(hx - kx) - kr)
                    if r_hole >= 3.2:
                        seg = safe_cut(seg, make_cyl_y(hx, lh_y0, lh_y1, z_m + zm_loc, r_hole))

            # Add Dual Straight Carbon Spar Sleeves + Servo Wire Tunnel Sleeve (strictly inside hollow skin!)
            zm0_m, th_main0, _ = airfoil_thick_at(up0, lo0, c0, 0.30)
            zm1_m, th_main1, _ = airfoil_thick_at(up1, lo1, c1, 0.30)
            zm0_s, th_sec0, _ = airfoil_thick_at(up0, lo0, c0, 0.58)
            zm1_s, th_sec1, _ = airfoil_thick_at(up1, lo1, c1, 0.58)
            _, th_w0, _ = airfoil_thick_at(up0, lo0, c0, 0.44)
            _, th_w1, _ = airfoil_thick_at(up1, lo1, c1, 0.44)

            use_main_spar = min(th_main0, th_main1) > (2.0 * main_r_out + 3.8)
            use_sec_spar = min(th_sec0, th_sec1) > (2.0 * sec_r_out + 3.8)
            use_wire = (y0 <= servo_y + 18.0) and (min(th_w0, th_w1) > (2.0 * wire_r_out + 3.8))

            if use_main_spar:
                seg = safe_fuse(seg, make_cyl_y(x_main_sp, y0, y1, z_sp_m_global, main_r_out))
                seg = safe_cut(seg, make_cyl_y(x_main_sp, y0 - 2.0, y1 + 2.0, z_sp_m_global, main_r_in))

            if use_sec_spar:
                seg = safe_fuse(seg, make_cyl_y(x_sec_sp, y0, y1, z_sp_s_global, sec_r_out))
                seg = safe_cut(seg, make_cyl_y(x_sec_sp, y0 - 2.0, y1 + 2.0, z_sp_s_global, sec_r_in))

            # Servo wire tunnel (up to servo bay)
            if use_wire:
                wt_end = min(y1, servo_y + 14.0)
                seg = safe_fuse(seg, make_cyl_y(x_wire_sp, y0, wt_end, z_wire_global, wire_r_out))
                seg = safe_cut(seg, make_cyl_y(x_wire_sp, y0 - 2.0, wt_end + 2.0, z_wire_global, wire_r_in))

            # Underside Servo Pocket Bay (9g micro servo: 24x13x16 mm) + pushrod exit + wire drop!
            if y0 <= servo_y <= y1:
                up_s, lo_s, c_s, le_s, z_s, _ = wing_station(cfg, up_r, lo_r, up_t, lo_t, servo_y)
                sx_c = le_s + 0.50 * c_s
                pocket = make_box_xyz(sx_c - 12.0, sx_c + 12.0, servo_y - 6.5, servo_y + 6.5, z_s - 24.0, z_s + 4.5)
                seg = safe_cut(seg, pocket)
                seg = safe_cut(seg, make_box_xyz(sx_c + 10.0, sx_c + 34.0, servo_y - 3.0, servo_y + 3.0, z_s - 20.0, z_s - 2.0))
                seg = safe_cut(seg, make_cyl_x(x_wire_sp - 2.0, sx_c, servo_y, z_s + 1.0, 3.0))

            # Separate Bed-Safe Aileron Control Surface & Real 1.5 mm Hinge Gap Cutout!
            ay0 = max(y0, y_ail_start)
            ay1 = min(y1, y_ail_end)
            if ay1 > ay0 + 12.0:
                up_a0, lo_a0, c_a0, le_a0, z_a0, w_a0 = wing_station(cfg, up_r, lo_r, up_t, lo_t, ay0)
                up_a1, lo_a1, c_a1, le_a1, z_a1, w_a1 = wing_station(cfg, up_r, lo_r, up_t, lo_t, ay1)
                xh0 = le_a0 + hinge_frac * c_a0
                xh1 = le_a1 + hinge_frac * c_a1
                # Cut clean hinge cove wedge out of main wing
                gap_box = make_box_xyz(min(xh0, xh1) - 1.5, max(le_a0 + c_a0, le_a1 + c_a1) + 25.0, ay0, ay1, min(z_a0, z_a1) - 35.0, max(z_a0, z_a1) + 35.0)
                raw_ail = make_wing_loft_solid(
                    airfoil_section_2d(up_a0, lo_a0, c_a0, le_a0, z_a0, w_a0, min_te_mm=1.2),
                    ay0 + 0.8,
                    airfoil_section_2d(up_a1, lo_a1, c_a1, le_a1, z_a1, w_a1, min_te_mm=1.2),
                    ay1 - 0.8,
                )
                ail_clip = make_box_xyz(min(xh0, xh1) + 1.2, max(le_a0 + c_a0, le_a1 + c_a1) + 25.0, ay0 + 0.5, ay1 - 0.5, min(z_a0, z_a1) - 35.0, max(z_a0, z_a1) + 35.0)
                ail_seg = safe_intersect(raw_ail, ail_clip)
                seg = safe_cut(seg, gap_box)
                if ail_seg is not None:
                    # Control horn boss on inboard aileron underside
                    yh = 0.5 * (ay0 + ay1)
                    _, _, ch, leh, zh, _ = wing_station(cfg, up_r, lo_r, up_t, lo_t, yh)
                    horn_x = leh + (hinge_frac + 0.05) * ch
                    horn = make_box_xyz(horn_x - 3.5, horn_x + 7.5, yh - 1.5, yh + 1.5, zh - 14.0, zh + 1.0)
                    horn = safe_cut(horn, make_cyl_y(horn_x + 3.5, yh - 3.0, yh + 3.0, zh - 10.0, 0.9))
                    ail_seg = safe_fuse(ail_seg, horn)
                    if sign < 0:
                        ail_seg = b3d.mirror(ail_seg, b3d.Plane.XZ)
                    ail_name = f"aileron_{idx}_{side_tag}"
                    printable[ail_name] = (ail_seg, "LW-PLA")

            # Segment naming matching contract (wing_inner_R is guaranteed for gmsh!)
            if idx == 0:
                seg_name = f"wing_inner_{side_tag}"
            elif idx == n_segs - 1:
                seg_name = f"wing_tip_{side_tag}"
            else:
                seg_name = f"wing_mid{idx}_{side_tag}"

            if sign < 0:
                seg = b3d.mirror(seg, b3d.Plane.XZ)
            printable[seg_name] = (seg, "LW-PLA")

    build_half_side("R", +1.0)
    build_half_side("L", -1.0)

    # Reference full-span straight main carbon spar centered on camber line
    spar_half = min(half_span - 160.0, 520.0)
    refs["ref_main_spar_cf"] = make_cyl_y(
        x_main_sp, -spar_half, spar_half,
        z_sp_m_global,
        0.5 * cfg.main_spar_od_mm,
    )
    return printable, refs


# ---------------------------------------------------------------------------
# 6. TWIN CARBON BOOMS, PETG BOOM PODS & VTOL 2+2 LIFT PODS
# ---------------------------------------------------------------------------

def build_booms_and_vtol_pods(
    cfg: AircraftConfig,
) -> tuple[dict[str, tuple[b3d.Shape, str]], dict[str, b3d.Shape]]:
    printable: dict[str, tuple[b3d.Shape, str]] = {}
    refs: dict[str, b3d.Shape] = {}

    boom_r_in = 0.5 * (cfg.boom_od_mm + cfg.spar_clearance_mm)
    boom_r_out = boom_r_in + 4.0
    _, _, c_b, le_b, z_b, _ = wing_station(
        cfg,
        *naca4_upper_lower(cfg.airfoil, 12),
        *naca4_upper_lower(cfg.tip_airfoil, 12),
        cfg.boom_y_mm,
    )

    for tag, sign in [("R", +1.0), ("L", -1.0)]:
        by = sign * cfg.boom_y_mm
        # Reference carbon tail boom tube (12x10 mm CF)
        refs[f"ref_boom_cf_{tag}"] = make_cyl_x(cfg.boom_x_front_mm, cfg.boom_x_rear_mm, by, cfg.boom_z_mm, 0.5 * cfg.boom_od_mm)

        # PETG Boom-to-Wing Clamp Pod (boom_pod_R / boom_pod_L)
        px0 = le_b + 0.14 * c_b
        px1 = le_b + 0.68 * c_b
        pod = make_cyl_x(px0, px1, by, cfg.boom_z_mm, boom_r_out)
        # Wing saddle collar rising cleanly into underside of wing
        saddle = make_box_xyz(px0 + 4.0, px1 - 4.0, by - (boom_r_out + 2.5), by + (boom_r_out + 2.5), cfg.boom_z_mm, z_b + 2.5)
        pod = safe_fuse(pod, saddle)
        # Split pinch-clamp ear bosses + M3 bolt holes
        for ex in (px0 + 14.0, px1 - 14.0):
            ear = make_box_xyz(ex - 6.0, ex + 6.0, by - (boom_r_out + 8.0), by + (boom_r_out + 8.0), cfg.boom_z_mm - 5.0, cfg.boom_z_mm + 5.0)
            ear = safe_cut(ear, make_cyl_y(ex, by - (boom_r_out + 12.0), by + (boom_r_out + 12.0), cfg.boom_z_mm, 1.7))
            pod = safe_fuse(pod, ear)
        # Boom clamp bore (OD + 0.3 mm) + narrow pinch slit underside
        pod = safe_cut(pod, make_cyl_x(px0 - 4.0, px1 + 4.0, by, cfg.boom_z_mm, boom_r_in))
        pod = safe_cut(pod, make_box_xyz(px0 - 2.0, px1 + 2.0, by - 0.8, by + 0.8, cfg.boom_z_mm - boom_r_out - 2.0, cfg.boom_z_mm))
        printable[f"boom_pod_{tag}"] = (pod, "PETG")

        # VTOL 2+2 QuadPlane Lift Motor Pods!
        if cfg.mode == "vtol":
            for end_tag, vx in [("F", cfg.vtol_x_front_mm), ("R", cfg.vtol_x_rear_mm)]:
                pname = f"vtol_pod_{end_tag}{tag}"
                # Aerodynamic nacelle cradling CF boom + upper flat motor mount deck + lower ESC airflow pocket!
                p_top_z = cfg.boom_z_mm + boom_r_out + 12.0
                vpod = make_cyl_x(vx - 34.0, vx + 34.0, by, cfg.boom_z_mm, boom_r_out + 1.5)
                motor_pad_r = max(21.0, 0.5 * max(cfg.lift_mount_mm) + 10.5)
                deck = make_cyl_z(vx, by, cfg.boom_z_mm + 2.0, p_top_z, motor_pad_r)
                # Lower ESC cooling pocket shell
                esc_shell = make_box_xyz(vx - 26.0, vx + 26.0, by - 14.0, by + 14.0, cfg.boom_z_mm - 24.0, cfg.boom_z_mm - 1.0)
                vpod = safe_fuse(vpod, deck)
                vpod = safe_fuse(vpod, esc_shell)
                # Hollow ESC airflow channel straight along X (ram air cools ESC!)
                vpod = safe_cut(vpod, make_box_xyz(vx - 30.0, vx + 30.0, by - 10.5, by + 10.5, cfg.boom_z_mm - 20.5, cfg.boom_z_mm - boom_r_in - 1.5))
                # Boom bore (OD + 0.3 mm) + M3 clamp cross bolts
                vpod = safe_cut(vpod, make_cyl_x(vx - 40.0, vx + 40.0, by, cfg.boom_z_mm, boom_r_in))
                for ex in (vx - 22.0, vx + 22.0):
                    vpod = safe_cut(vpod, make_cyl_y(ex, by - 25.0, by + 25.0, cfg.boom_z_mm, 1.7))
                # Real top M3 lift motor bolt pattern + center shaft hole + cooling vents!
                vpod = safe_cut(vpod, make_cyl_z(vx, by, cfg.boom_z_mm + 1.0, p_top_z + 4.0, 4.5))
                for dx, dy in motor_bolt_offsets(cfg.lift_mount_mm):
                    vpod = safe_cut(vpod, make_cyl_z(vx + dx, by + dy, p_top_z - 9.0, p_top_z + 4.0, 1.7))
                for ang in (45.0, 135.0, 225.0, 315.0):
                    ar = math.radians(ang)
                    vpod = safe_cut(vpod, make_cyl_z(vx + 11.5 * math.cos(ar), by + 11.5 * math.sin(ar), p_top_z - 9.0, p_top_z + 4.0, 2.5))
                printable[pname] = (vpod, "PETG")

                # Reference lift motor bell + translucent prop disk
                refs[f"ref_vtol_motor_{end_tag}{tag}"] = make_cyl_z(vx, by, p_top_z, p_top_z + 18.0, 17.0)
                refs[f"ref_vtol_prop_{end_tag}{tag}"] = make_cyl_z(vx, by, p_top_z + 21.0, p_top_z + 23.0, 0.5 * cfg.lift_prop_in * 25.4)

    return printable, refs


# ---------------------------------------------------------------------------
# 7. H-TAIL EMPENNAGE (Horizontal Stab + Elevator, Dual Fins + Rudders)
# ---------------------------------------------------------------------------

def build_empennage(
    cfg: AircraftConfig,
) -> tuple[dict[str, tuple[b3d.Shape, str]], dict[str, b3d.Shape]]:
    printable: dict[str, tuple[b3d.Shape, str]] = {}
    refs: dict[str, b3d.Shape] = {}

    up_s, lo_s, _ = load_airfoil_upper_lower(cfg.tail_airfoil, 30)
    hc = cfg.hstab_chord_mm
    hx0 = cfg.hstab_le_x_mm
    hz = cfg.boom_z_mm
    h_half = cfg.boom_y_mm + 24.0
    h_pts = airfoil_section_2d(up_s, lo_s, hc, hx0, hz, 0.0, min_te_mm=1.0)
    h_hinge = hx0 + 0.70 * hc

    # Split horizontal stabilizer into L and R halves so each fits <= 220 mm bed!
    # Actually if boom_y > 210, split into 2 halves per side? Check bed width!
    n_h = max(1, math.ceil(h_half / 205.0))
    edges = np.linspace(0.0, h_half, n_h + 1)
    for tag, sign in [("R", +1.0), ("L", -1.0)]:
        elev_parts: list[b3d.Shape] = []
        for idx in range(n_h):
            y0, y1 = float(edges[idx]), float(edges[idx + 1])
            seg = make_wing_loft_solid(h_pts, y0, h_pts, y1)
            # CF spar bore (6x4 mm + clearance)
            seg = safe_cut(seg, make_cyl_y(hx0 + 0.30 * hc, y0 - 2.0, y1 + 2.0, hz, 0.5 * (cfg.hstab_spar_od_mm + cfg.spar_clearance_mm)))
            # Internal lightening bay between ribs
            if y1 - y0 > 60.0:
                in_p = airfoil_section_2d(up_s, lo_s, hc, hx0, hz, 0.0, wall_inset_mm=1.6, x_clip_max_frac=0.64)
                seg = safe_cut(seg, make_wing_loft_solid(in_p, y0 + 2.4, in_p, y1 - 2.4))
            # Cut elevator hinge gap (1.5 mm)
            el_raw = safe_intersect(seg, make_box_xyz(h_hinge + 1.0, hx0 + hc + 10.0, y0 + 0.6, y1 - 0.6, hz - 25.0, hz + 25.0))
            seg = safe_cut(seg, make_box_xyz(h_hinge - 1.0, hx0 + hc + 10.0, y0 - 0.5, y1 + 0.5, hz - 25.0, hz + 25.0))
            if el_raw is not None:
                elev_parts.append(el_raw)
            name = f"hstab_{tag}" if n_h == 1 else f"hstab{idx}_{tag}"
            if sign < 0:
                seg = b3d.mirror(seg, b3d.Plane.XZ)
            printable[name] = (seg, "LW-PLA")
        if elev_parts:
            el = elev_parts[0]
            for ep in elev_parts[1:]:
                el = safe_fuse(el, ep)
            if sign < 0:
                el = b3d.mirror(el, b3d.Plane.XZ)
            printable[f"elevator_{tag}"] = (el, "LW-PLA")

    refs["ref_hstab_spar_cf"] = make_cyl_y(hx0 + 0.30 * hc, -h_half + 10.0, h_half - 10.0, hz, 0.5 * cfg.hstab_spar_od_mm)

    # Dual Swept Vertical Fins + Separate Rudders (symmetric NACA 0010 vertically along Z!)
    v_z0 = cfg.boom_z_mm - 34.0
    v_z1 = cfg.boom_z_mm + cfg.vfin_h_mm
    v_cr = cfg.vfin_chord_root_mm
    v_ct = cfg.vfin_chord_tip_mm
    sweep_x = 0.34 * cfg.vfin_h_mm
    vx0_r = cfg.boom_x_rear_mm - 0.88 * v_cr
    vx0_t = vx0_r + sweep_x

    def vert_airfoil_xy(chord: float, x0: float, y_center: float) -> list[tuple[float, float]]:
        pts_xz = airfoil_section_2d(up_s, lo_s, chord, x0, y_center, 0.0, min_te_mm=1.0)
        return [(px, py) for px, py in pts_xz]  # (X, Y)

    for tag, sign in [("R", +1.0), ("L", -1.0)]:
        by = sign * cfg.boom_y_mm
        p0_xy = vert_airfoil_xy(v_cr, vx0_r, by)
        p1_xy = vert_airfoil_xy(v_ct, vx0_t, by)
        w0 = b3d.Wire.make_polygon([b3d.Vector(x, y, v_z0) for x, y in p0_xy], close=True)
        w1 = b3d.Wire.make_polygon([b3d.Vector(x, y, v_z1) for x, y in p1_xy], close=True)
        fin = loft_wires([w0, w1], ruled=True)
        # Boom end socket collar & bore
        socket = make_cyl_x(vx0_r - 2.0, cfg.boom_x_rear_mm + 4.0, by, cfg.boom_z_mm, 0.5 * cfg.boom_od_mm + 3.8)
        fin = safe_fuse(fin, socket)
        fin = safe_cut(fin, make_cyl_x(vx0_r - 8.0, cfg.boom_x_rear_mm + 8.0, by, cfg.boom_z_mm, 0.5 * (cfg.boom_od_mm + cfg.spar_clearance_mm)))
        # Separate rudder cutout (aft 32% chord)
        r_hinge = 0.5 * (vx0_r + vx0_t) + 0.66 * (0.5 * (v_cr + v_ct))
        rud_raw = safe_intersect(fin, make_box_xyz(r_hinge + 1.0, max(vx0_r + v_cr, vx0_t + v_ct) + 12.0, by - 22.0, by + 22.0, v_z0 + 4.0, v_z1 - 4.0))
        fin = safe_cut(fin, make_box_xyz(r_hinge - 1.0, max(vx0_r + v_cr, vx0_t + v_ct) + 12.0, by - 22.0, by + 22.0, v_z0 + 4.0, v_z1 - 4.0))
        printable[f"vfin_{tag}"] = (fin, "LW-PLA")
        if rud_raw is not None:
            printable[f"rudder_{tag}"] = (rud_raw, "LW-PLA")

    return printable, refs


# ---------------------------------------------------------------------------
# 8. EXPORT, WATERTIGHT AUDIT, THIN-WALL MASS AUDIT & GMSH 3D MESH
# ---------------------------------------------------------------------------

def shape_to_trimesh(shape: b3d.Shape, tol: float = 0.55) -> trimesh.Trimesh:
    import tempfile
    with tempfile.NamedTemporaryFile(suffix=".stl", delete=False) as tf:
        tmp_p = Path(tf.name)
    try:
        b3d.export_stl(shape, str(tmp_p), tolerance=tol, angular_tolerance=0.25)
        tm = trimesh.load(str(tmp_p), force="mesh")
        if isinstance(tm, trimesh.Scene):
            tm = tm.dump(concatenate=True)
        return tm
    finally:
        tmp_p.unlink(missing_ok=True)


def run_gmsh_wing_mesh(step_path: Path, msh_path: Path) -> dict[str, Any]:
    """Generates a REAL 3D tetrahedral gmsh mesh from wing_inner_R.step."""
    res: dict[str, Any] = {"file": msh_path.name, "nodes": 0, "tetrahedra": 0, "min_sicn": 0.0, "status": "SKIPPED"}
    try:
        import gmsh
        gmsh.initialize()
        gmsh.option.setNumber("General.Terminal", 0)
        gmsh.option.setNumber("Geometry.OCCFixDegenerated", 1)
        gmsh.option.setNumber("Geometry.OCCFixSmallEdges", 1)
        gmsh.option.setNumber("Geometry.OCCFixSmallFaces", 1)
        gmsh.option.setNumber("Geometry.OCCAutoFix", 1)
        gmsh.model.add("wing_inner_R")
        gmsh.model.occ.importShapes(str(step_path))
        gmsh.model.occ.synchronize()
        gmsh.model.occ.removeAllDuplicates()
        gmsh.model.occ.synchronize()
        gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 8)
        gmsh.option.setNumber("Mesh.CharacteristicLengthMin", 3.0)
        gmsh.option.setNumber("Mesh.CharacteristicLengthMax", 14.0)
        gmsh.option.setNumber("Mesh.Algorithm", 6)
        gmsh.option.setNumber("Mesh.Algorithm3D", 1)
        gmsh.option.setNumber("Mesh.Optimize", 1)
        try:
            gmsh.model.mesh.generate(3)
        except Exception:
            gmsh.model.mesh.clear()
            gmsh.option.setNumber("Mesh.CharacteristicLengthMin", 4.0)
            gmsh.option.setNumber("Mesh.CharacteristicLengthMax", 16.0)
            gmsh.option.setNumber("Mesh.Algorithm", 1)
            gmsh.option.setNumber("Mesh.Algorithm3D", 10)
            gmsh.model.mesh.generate(3)
        gmsh.write(str(msh_path))

        node_tags, _, _ = gmsh.model.mesh.getNodes()
        tet_tags = []
        for et, tags, _ in zip(*gmsh.model.mesh.getElements(3)):
            if et == 4:  # 4-node tetrahedron
                tet_tags.extend(list(tags))
        min_sicn = 0.0
        if tet_tags:
            quals = gmsh.model.mesh.getElementQualities(tet_tags[:20000], "minSICN")
            min_sicn = float(np.min(quals)) if len(quals) else 0.0
        gmsh.finalize()
        res.update({
            "nodes": int(len(node_tags)),
            "tetrahedra": int(len(tet_tags)),
            "min_sicn": round(min_sicn, 4),
            "status": "OK" if len(tet_tags) > 0 else "NO_TETS",
        })
    except Exception as exc:
        try:
            import gmsh
            gmsh.finalize()
        except Exception:
            pass
        res["status"] = f"ERROR: {exc}"
    return res


def export_and_audit(
    cfg: AircraftConfig,
    printable: dict[str, tuple[b3d.Shape, str]],
    refs: dict[str, b3d.Shape],
) -> tuple[list[dict[str, Any]], float, dict[str, Any], dict[str, trimesh.Trimesh]]:
    out = cfg.out_dir
    out.mkdir(parents=True, exist_ok=True)
    part_records: list[dict[str, Any]] = []
    meshes_printable: dict[str, trimesh.Trimesh] = {}
    total_printed_g = 0.0

    for name, (shape, mat) in printable.items():
        stl_p = out / f"{name}.stl"
        step_p = out / f"{name}.step"
        b3d.export_step(shape, str(step_p))
        b3d.export_stl(shape, str(stl_p), tolerance=0.45, angular_tolerance=0.20)
        tm = trimesh.load(str(stl_p), force="mesh")
        if not tm.is_watertight:
            # Attempt deterministic manifold fix & re-export if minor seam defect
            tm.merge_vertices()
            tm.fill_holes()
            trimesh.repair.fix_normals(tm)
            if tm.is_watertight:
                tm.export(str(stl_p))
        watertight = bool(tm.is_watertight)
        if not watertight:
            cfg.warnings.append(f"UYARI: {name}.stl watertight=False!")
        meshes_printable[name] = tm

        ext = tm.extents.tolist() if tm.extents is not None else [0.0, 0.0, 0.0]
        # Fits 220x220x250 in best axis orientation (sorted dims vs sorted bed dims)
        s_ext = sorted(ext)
        s_bed = sorted([BED_X, BED_Y, BED_Z])
        fits_bed = all(e <= b + 0.5 for e, b in zip(s_ext, s_bed))
        if not fits_bed:
            cfg.warnings.append(f"UYARI: {name} boyutu {[round(v,1) for v in ext]} mm -> 220x220x250 tablasina sigmiyor!")

        area_cm2 = float(tm.area) / 100.0
        vol_cm3 = abs(float(tm.volume)) / 1000.0
        if mat == "LW-PLA":
            # True OrcaSlicer LW-PLA thin-wall mass: 1x 0.48mm shell + 3% cubic infill, rho=0.62 g/cm3
            # (area_cm2 * 0.048 cm wall * 0.62 + vol_cm3 * 0.03 * 0.62) — divide surface area by 2 for single-skin approx
            wall_cm = 0.048
            rho = 0.62
            est_g = (0.52 * area_cm2 * wall_cm + 0.03 * vol_cm3) * rho
            solid_g = vol_cm3 * rho
        else:
            # PETG functional part: 3 walls + 30% infill
            rho = 1.27
            est_g = vol_cm3 * 0.52 * rho
            solid_g = vol_cm3 * rho
        total_printed_g += est_g

        part_records.append({
            "name": name,
            "material": mat,
            "stl": str(stl_p),
            "step": str(step_p),
            "watertight": watertight,
            "bbox_mm": [round(v, 1) for v in ext],
            "fits_bed_220x220x250": fits_bed,
            "surface_area_cm2": round(area_cm2, 1),
            "volume_cm3": round(vol_cm3, 1),
            "est_printed_mass_g": round(est_g, 1),
            "cad_solid_mass_g": round(solid_g, 1),
        })

    # Export full ASSEMBLY.step & ASSEMBLY.stl (printable + reference solids!)
    all_shapes: list[b3d.Shape] = [s for s, _ in printable.values()] + list(refs.values())
    asm_comp = b3d.Compound(children=all_shapes)
    asm_step = out / "ASSEMBLY.step"
    asm_stl = out / "ASSEMBLY.stl"
    b3d.export_step(asm_comp, str(asm_step))
    b3d.export_stl(asm_comp, str(asm_stl), tolerance=0.8, angular_tolerance=0.30)

    # Real gmsh 3D tetrahedral mesh on wing_inner_R.step
    gmsh_res: dict[str, Any] = {"file": "wing_inner_R.msh", "nodes": 0, "tetrahedra": 0, "min_sicn": 0.0, "status": "MISSING_WING"}
    wing_step = out / "wing_inner_R.step"
    if wing_step.is_file():
        gmsh_res = run_gmsh_wing_mesh(wing_step, out / "wing_inner_R.msh")

    return part_records, round(total_printed_g, 1), gmsh_res, meshes_printable


# ---------------------------------------------------------------------------
# 9. CRISP SHADED 2D DEPTH-SORTED RENDERS (4view.png & internal_cutaway.png)
# ---------------------------------------------------------------------------

def part_color(name: str) -> tuple[tuple[float, float, float], float]:
    n = name.lower()
    if n.startswith("fuse_") or n == "canopy_hatch":
        return (0.28, 0.44, 0.62), 1.0
    if "battery_tray" in n or "firewall" in n or "boom_pod" in n:
        return (0.90, 0.42, 0.14), 1.0
    if "vtol_pod" in n:
        return (0.86, 0.25, 0.18), 1.0
    if "aileron" in n or "elevator" in n or "rudder" in n:
        return (0.95, 0.68, 0.16), 1.0
    if "wing_" in n or "hstab" in n or "vfin" in n:
        return (0.82, 0.87, 0.92), 1.0
    if "ref_boom" in n or "ref_main_spar" in n or "ref_hstab_spar" in n:
        return (0.12, 0.14, 0.16), 1.0
    if "ref_battery" in n:
        return (0.18, 0.68, 0.36), 1.0
    if "ref_fc" in n:
        return (0.12, 0.56, 0.85), 1.0
    if "ref_pdb" in n:
        return (0.15, 0.48, 0.28), 1.0
    if "ref_camera" in n or "ref_gps" in n:
        return (0.22, 0.22, 0.25), 1.0
    if "ref_pusher_motor" in n or "ref_vtol_motor" in n:
        return (0.72, 0.20, 0.18), 1.0
    if "prop" in n:
        return (0.20, 0.82, 0.95), 0.26
    return (0.65, 0.68, 0.72), 1.0


def build_view_basis(view: str) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Returns orthonormal (right_u, up_v, toward_cam_w) in global (X=aft, Y=right, Z=up)."""
    if view == "top":
        return np.array([1.0, 0.0, 0.0]), np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, 1.0])
    if view == "side":
        return np.array([1.0, 0.0, 0.0]), np.array([0.0, 0.0, 1.0]), np.array([0.0, -1.0, 0.0])
    if view == "front":
        return np.array([0.0, 1.0, 0.0]), np.array([0.0, 0.0, 1.0]), np.array([-1.0, 0.0, 0.0])
    # Isometric front-starboard-above view looking toward aircraft
    w = np.array([-0.68, 0.58, 0.45])
    w = w / np.linalg.norm(w)
    up_hint = np.array([0.0, 0.0, 1.0])
    u = np.cross(up_hint, w)
    u = u / np.linalg.norm(u)
    v = np.cross(w, u)
    return u, v, w


def render_mesh_collection(
    ax: plt.Axes,
    items: list[tuple[str, trimesh.Trimesh]],
    view: str,
    title: str,
    max_tris_per_part: int = 3500,
) -> tuple[float, float, float, float]:
    u, v, w = build_view_basis(view)
    light = np.array([-0.35, 0.35, 0.87])
    light /= np.linalg.norm(light)
    # View-space directional light
    light_w = 0.65 * w + 0.35 * light
    light_w /= np.linalg.norm(light_w)

    polys = []
    colors = []
    depths = []

    xmin, xmax, ymin, ymax = 1e9, -1e9, 1e9, -1e9
    for name, tm in items:
        if len(tm.faces) == 0:
            continue
        tris = tm.triangles
        norms = tm.face_normals
        # Skip backfaces for opaque solids in iso/ortho? Keep double-sided shading so cutaway inner walls render!
        if len(tris) > max_tris_per_part:
            step = max(1, len(tris) // max_tris_per_part)
            tris = tris[::step]
            norms = norms[::step]

        pts_u = tris @ u
        pts_v = tris @ v
        pts_w = tris @ w
        d_mean = pts_w.mean(axis=1)

        base_rgb, alpha = part_color(name)
        ndotl = np.abs(norms @ light_w)
        shade = 0.34 + 0.66 * ndotl

        face_2d = np.stack([pts_u, pts_v], axis=-1)  # (N,3,2)
        xmin = min(xmin, float(pts_u.min()))
        xmax = max(xmax, float(pts_u.max()))
        ymin = min(ymin, float(pts_v.min()))
        ymax = max(ymax, float(pts_v.max()))

        for k in range(len(face_2d)):
            polys.append(face_2d[k])
            s = float(shade[k])
            colors.append((min(1.0, base_rgb[0] * s), min(1.0, base_rgb[1] * s), min(1.0, base_rgb[2] * s), alpha))
            depths.append(float(d_mean[k]) - (15.0 if alpha < 1.0 else 0.0))

    order = np.argsort(depths)
    polys_s = [polys[i] for i in order]
    colors_s = [colors[i] for i in order]

    pc = PolyCollection(polys_s, facecolors=colors_s, edgecolors=(0.08, 0.10, 0.12, 0.06), linewidths=0.18, antialiased=True)
    ax.add_collection(pc)
    pad_x = max(25.0, 0.06 * (xmax - xmin))
    pad_y = max(25.0, 0.06 * (ymax - ymin))
    ax.set_xlim(xmin - pad_x, xmax + pad_x)
    ax.set_ylim(ymin - pad_y, ymax + pad_y)
    ax.set_aspect("equal", adjustable="box")
    ax.set_facecolor("#F4F6F9")
    ax.grid(True, linestyle=":", linewidth=0.5, color="#B8C2CC", alpha=0.8)
    ax.set_title(title, fontsize=10, fontweight="bold", color="#1A2530")
    ax.tick_params(labelsize=7.5)
    return xmin, xmax, ymin, ymax


def slice_meshes_to_segments(
    items: list[tuple[str, trimesh.Trimesh]],
    plane_origin: tuple[float, float, float],
    plane_normal: tuple[float, float, float],
    proj_axes: tuple[int, int],
) -> list[tuple[str, np.ndarray]]:
    segs: list[tuple[str, np.ndarray]] = []
    for name, tm in items:
        try:
            lines = trimesh.intersections.mesh_plane(tm, plane_normal=plane_normal, plane_origin=plane_origin)
            if lines is not None and len(lines) > 0:
                segs.append((name, lines[:, :, list(proj_axes)]))
        except Exception:
            continue
    return segs


def render_4view(
    cfg: AircraftConfig,
    printable_meshes: dict[str, trimesh.Trimesh],
    refs: dict[str, b3d.Shape],
    out_png: Path,
) -> None:
    ref_meshes = {k: shape_to_trimesh(v, tol=1.2) for k, v in refs.items()}
    items = list(printable_meshes.items()) + list(ref_meshes.items())

    fig, axes = plt.subplots(2, 2, figsize=(15, 10.5), dpi=150)
    fig.patch.set_facecolor("#FFFFFF")
    mode_lbl = "QUADPLANE VTOL (2+2)" if cfg.mode == "vtol" else "SABIT KANAT (TWIN-BOOM PUSHER)"
    clr = cfg.clearances
    status_str = "BOSLUKLAR: PASS" if clr["all_ok"] else "BOSLUKLAR: REVIEW"
    fig.suptitle(
        f"{cfg.name}  |  {mode_lbl}  |  b={cfg.span_mm:.0f} mm  c={cfg.root_chord_mm:.0f}/{cfg.tip_chord_mm:.0f} mm  "
        f"Washout={cfg.washout_deg:.1f}°  |  CG≈%{cfg.estimated_cg_mac_pct:.1f} MAC  |  {status_str}",
        fontsize=12, fontweight="bold", color="#102030", y=0.985,
    )

    render_mesh_collection(axes[0, 0], items, "iso", "IZOMETRIK GORUNUS (3B)")
    render_mesh_collection(axes[0, 1], items, "top", "USTTEN (XY) — Pervane / Kanat / Boom Boslugu")
    render_mesh_collection(axes[1, 0], items, "side", "YANDAN (XZ) — High-Wing, Batarya & H-Tail")
    render_mesh_collection(axes[1, 1], items, "front", "ONDEN (YZ) — Itici & VTOL Pervane Bosluklari")

    # Overlay exact pusher prop circle & clearance annotation on FRONT view
    ax_f = axes[1, 1]
    r_p = 0.5 * cfg.pusher_prop_in * 25.4
    ax_f.add_patch(Circle((0.0, cfg.pusher_z_mm), r_p, fill=False, edgecolor="#0077B6", linestyle="--", linewidth=1.4, label=f"Pusher {cfg.pusher_prop_in:.0f}\""))
    ax_f.text(0.0, cfg.pusher_z_mm - r_p - 18.0, f"Boom-Prop: {clr['pusher_prop_boom_mm']:.1f} mm", ha="center", va="top", fontsize=7.5, color="#005580", fontweight="bold", bbox=dict(boxstyle="round,pad=0.2", fc="white", ec="#0077B6", alpha=0.85))
    ax_f.legend(loc="upper right", fontsize=7.5)

    # Overlay CG marker on SIDE and TOP views with crisp white backing
    y_mac = (cfg.span_mm / 6.0) * (1.0 + 2.0 * (cfg.tip_chord_mm / cfg.root_chord_mm)) / (1.0 + cfg.tip_chord_mm / cfg.root_chord_mm)
    x_sp_const = cfg.wing_le_x_mm + 0.30 * cfg.root_chord_mm
    cg_x = (x_sp_const - 0.30 * cfg.mac_mm) + y_mac * math.tan(math.radians(cfg.sweep_deg)) + 0.01 * cfg.estimated_cg_mac_pct * cfg.mac_mm
    pill = dict(boxstyle="round,pad=0.18", fc="white", ec="#D62828", alpha=0.9, lw=0.7)
    axes[0, 1].plot(cg_x, 0.0, "o", color="#D62828", markersize=7, zorder=10)
    axes[0, 1].text(cg_x + 28.0, 42.0, f"CG %{cfg.estimated_cg_mac_pct:.1f}", color="#B01E1E", fontsize=7.5, fontweight="bold", bbox=pill, zorder=11)
    axes[1, 0].plot(cg_x, 0.0, "o", color="#D62828", markersize=7, zorder=10)
    axes[1, 0].text(cg_x, -68.0, f"CG %{cfg.estimated_cg_mac_pct:.1f}", color="#B01E1E", fontsize=7.2, fontweight="bold", ha="center", bbox=pill, zorder=11)

    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.96))
    fig.savefig(str(out_png), dpi=150)
    plt.close(fig)


def render_internal_cutaway(
    cfg: AircraftConfig,
    printable_meshes: dict[str, trimesh.Trimesh],
    refs: dict[str, b3d.Shape],
    out_png: Path,
) -> None:
    """Renders 4-panel internal cutaway proving ALL hardware bays, standoffs, ribs & vents."""
    ref_meshes = {k: shape_to_trimesh(v, tol=1.0) for k, v in refs.items()}
    fuse_names = [k for k in ("fuse_front", "fuse_mid", "fuse_rear", "canopy_hatch", "battery_tray_PETG", "firewall_PETG") if k in printable_meshes]
    fuse_items = [(k, printable_meshes[k]) for k in fuse_names]
    fuse_refs = [(k, ref_meshes[k]) for k in ("ref_battery", "ref_fc", "ref_pdb", "ref_camera", "ref_gps", "ref_pusher_motor") if k in ref_meshes]
    wing_items = [(k, v) for k, v in printable_meshes.items() if k.startswith("wing_") or k.startswith("aileron_")]

    fig, axes = plt.subplots(2, 2, figsize=(15.5, 10.5), dpi=150)
    fig.patch.set_facecolor("#FFFFFF")
    fig.suptitle(
        f"{cfg.name} — IC YERLESIM, KABURGA & MONTAJ KESITLERI (GERCEK 3B CAD KESITI)",
        fontsize=12, fontweight="bold", color="#102030", y=0.985,
    )

    # Panel 1: Exact Fuselage Side Cross-Section (Y = 0)
    ax1 = axes[0, 0]
    segs_side = slice_meshes_to_segments(fuse_items + fuse_refs, (0.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0, 2))
    for name, lines in segs_side:
        rgb, _ = part_color(name)
        lw = 1.6 if "ref_" not in name else 2.0
        for seg in lines:
            ax1.plot(seg[:, 0], seg[:, 1], color=rgb, linewidth=lw)
    ap_kw = dict(arrowstyle="->", lw=0.8, color="#334155")
    bx_kw = dict(boxstyle="round,pad=0.18", fc="white", ec="none", alpha=0.88)
    ax1.annotate("19×19 Kamera\n+ Lens Port", xy=(18, 2), xytext=(2, 82), fontsize=6.9, fontweight="bold", color="#1B3A4B", arrowprops=ap_kw, bbox=bx_kw)
    ax1.annotate("Kizakli Pil Tablasi\n+ Batarya", xy=(cfg.bat_center_x_mm, cfg.bat_z_bot_mm + 22), xytext=(cfg.bat_center_x_mm + 4, 96), fontsize=7.1, fontweight="bold", color="#186A3B", arrowprops=ap_kw, bbox=bx_kw)
    ax1.annotate("FC (30.5/20)\nM3 Insert", xy=(cfg.fc_x_mm, cfg.deck_z_mm + 8), xytext=(cfg.fc_x_mm - 26, -108), fontsize=7.2, fontweight="bold", color="#005F99", arrowprops=ap_kw, bbox=bx_kw)
    ax1.annotate(f"PDB ({cfg.pdb_standoff_mm[0]:.0f}×{cfg.pdb_standoff_mm[1]:.0f})\nM3 Insert", xy=(cfg.pdb_x_mm, cfg.deck_z_mm + 7), xytext=(cfg.pdb_x_mm + 16, -108), fontsize=7.2, fontweight="bold", color="#145A32", arrowprops=ap_kw, bbox=bx_kw)
    ax1.annotate("Ust Duz\nGPS Yuvasi", xy=(cfg.gps_x_mm, cfg.fuse_h_mm * 0.42), xytext=(cfg.gps_x_mm - 24, 96), fontsize=7.2, fontweight="bold", color="#333333", arrowprops=ap_kw, bbox=bx_kw)
    ax1.annotate("PETG Firewall\n+ Motor", xy=(cfg.fuse_len_mm - 4, 0), xytext=(cfg.fuse_len_mm - 125, -108), fontsize=7.2, fontweight="bold", color="#B34700", arrowprops=ap_kw, bbox=bx_kw)
    ax1.set_title("1. GOVDE YAN KESIT (Y = 0 mm) — Ic Duvar, Bulkhead, Pil, FC/PDB & Firewall", fontsize=9.5, fontweight="bold")
    ax1.set_xlim(-25, cfg.fuse_len_mm + 65)
    ax1.set_ylim(-135, 135)
    ax1.set_aspect("equal", adjustable="box")
    ax1.set_facecolor("#F8FAFC")
    ax1.grid(True, linestyle=":", linewidth=0.5, color="#CBD5E1")
    ax1.set_xlabel("X (mm) — Burun -> Kuyruk")
    ax1.set_ylabel("Z (mm)")

    # Panel 2: Exact Fuselage Top Cross-Section (at M3 standoff mid-height + overlay battery tray!)
    ax2 = axes[0, 1]
    z_cut_deck = cfg.deck_z_mm + 3.0
    segs_top = slice_meshes_to_segments(fuse_items + fuse_refs, (0.0, 0.0, z_cut_deck), (0.0, 0.0, 1.0), (0, 1))
    segs_fc_ref = slice_meshes_to_segments(
        [(k, ref_meshes[k]) for k in ("ref_fc", "ref_pdb") if k in ref_meshes],
        (0.0, 0.0, cfg.deck_z_mm + 8.0), (0.0, 0.0, 1.0), (0, 1),
    )
    segs_bat = slice_meshes_to_segments(
        [(k, ref_meshes[k]) for k in ("ref_battery",) if k in ref_meshes],
        (0.0, 0.0, cfg.bat_z_bot_mm + 12.0), (0.0, 0.0, 1.0), (0, 1),
    )
    segs_tray = slice_meshes_to_segments(
        [(k, printable_meshes[k]) for k in ("battery_tray_PETG",) if k in printable_meshes],
        (0.0, 0.0, cfg.bat_z_bot_mm + 1.8), (0.0, 0.0, 1.0), (0, 1),
    )
    for name, lines in segs_tray + segs_bat + segs_fc_ref + segs_top:
        rgb, _ = part_color(name)
        ls = "--" if name in ("battery_tray_PETG", "ref_battery") else "-"
        for seg in lines:
            ax2.plot(seg[:, 0], seg[:, 1], color=rgb, linewidth=1.5, linestyle=ls)
    ax2.text(cfg.bat_center_x_mm, 0, "PIL\n(Kizakli)", ha="center", va="center", fontsize=7.2, color="#145A32", fontweight="bold")
    ax2.text(cfg.fc_x_mm, 0, "FC", ha="center", va="center", fontsize=7.2, color="#005F99", fontweight="bold")
    ax2.text(cfg.pdb_x_mm, 0, "PDB", ha="center", va="center", fontsize=7.2, color="#145A32", fontweight="bold")
    ax2.text(cfg.fc_x_mm + 24, cfg.fuse_w_mm * 0.42, "VTX / Anten", ha="center", fontsize=7, color="#804000", bbox=bx_kw)
    ax2.text(cfg.fc_x_mm + 24, -cfg.fuse_w_mm * 0.42, "ELRS / Anten", ha="center", fontsize=7, color="#804000", bbox=bx_kw)
    ax2.set_title("2. GOVDE UST KESIT (M3 Insert + Pil Tablasi) — Ray, Kayis, ELRS/VTX", fontsize=9.5, fontweight="bold")
    ax2.set_xlim(-20, cfg.fuse_len_mm + 50)
    ax2.set_ylim(-cfg.fuse_w_mm * 0.95, cfg.fuse_w_mm * 0.95)
    ax2.set_aspect("equal", adjustable="box")
    ax2.set_facecolor("#F8FAFC")
    ax2.grid(True, linestyle=":", linewidth=0.5, color="#CBD5E1")
    ax2.set_xlabel("X (mm)")
    ax2.set_ylabel("Y (mm)")

    # Panel 3: Wing Internal Rib & Spar Sleeve Cutaway (Horizontal slice across right wing!)
    ax3 = axes[1, 0]
    w_right = [(k, v) for k, v in wing_items if k.endswith("_R")]
    z_slice_w = cfg.wing_root_z_mm + 3.2
    segs_w = slice_meshes_to_segments(w_right, (0.0, 0.0, z_slice_w), (0.0, 0.0, 1.0), (1, 0))  # (Y, X)
    for name, lines in segs_w:
        for seg in lines:
            ax3.plot(seg[:, 0], seg[:, 1], color="#1D3557" if "wing" in name else "#D97706", linewidth=1.35)
    ax3.set_title("3. SAG KANAT IC KESITI (Kaburgalar ~48 mm, Cift Spar Kanali, Kablo Tuneli & Aileron)", fontsize=9.5, fontweight="bold")
    ax3.set_xlim(30, 0.5 * cfg.span_mm + 20)
    ax3.set_ylim(cfg.wing_le_x_mm + cfg.root_chord_mm + 20, cfg.wing_le_x_mm - 20)  # LE at top
    ax3.set_aspect("equal", adjustable="box")
    ax3.set_facecolor("#F8FAFC")
    ax3.grid(True, linestyle=":", linewidth=0.5, color="#CBD5E1")
    ax3.set_xlabel("Kanat Acikligi Y (mm)")
    ax3.set_ylabel("Veter X (mm) — Ust: LE")

    # Panel 4: Rear Firewall Closeup + Wing Rib/Spar Cross-Section (or VTOL Pod!)
    ax4 = axes[1, 1]
    if "wing_inner_R" in printable_meshes:
        w_in = printable_meshes["wing_inner_R"]
        fw = printable_meshes["firewall_PETG"]
        fw_x = float(0.5 * (fw.bounds[0][0] + fw.bounds[1][0]))
        segs_fw = slice_meshes_to_segments([("firewall_PETG", fw)], (fw_x, 0.0, 0.0), (1.0, 0.0, 0.0), (1, 2))
        for _, lines in segs_fw:
            for seg in lines:
                ax4.plot(seg[:, 0], seg[:, 1], color="#D35400", linewidth=2.0)
        if cfg.mode == "vtol" and "vtol_pod_FR" in printable_meshes:
            vp = printable_meshes["vtol_pod_FR"]
            vx = float(0.5 * (vp.bounds[0][0] + vp.bounds[1][0]))
            segs_vp = slice_meshes_to_segments([("vtol_pod_FR", vp)], (vx, 0.0, 0.0), (1.0, 0.0, 0.0), (1, 2))
            off_y = 115.0
            for _, lines in segs_vp:
                for seg in lines:
                    ax4.plot(seg[:, 0] - cfg.boom_y_mm + off_y, seg[:, 1] - cfg.boom_z_mm, color="#B91C1C", linewidth=1.8)
            ax4.text(off_y, -48, "VTOL Motor Pod\n(ESC Cebi + Boom)", ha="center", fontsize=7.5, fontweight="bold", color="#991B1B")
            ax4.set_xlim(-60, 195)
            ax4.set_ylim(-85, 85)
        else:
            segs_rib = slice_meshes_to_segments([("wing_inner_R", w_in)], (0.0, w_in.bounds[0][1] + 51.0, 0.0), (0.0, 1.0, 0.0), (0, 2))
            if not segs_rib:
                ym = float(0.5 * (w_in.bounds[0][1] + w_in.bounds[1][1]))
                segs_rib = slice_meshes_to_segments([("wing_inner_R", w_in)], (0.0, ym, 0.0), (0.0, 1.0, 0.0), (0, 2))
            off_x = 95.0
            for _, lines in segs_rib:
                for seg in lines:
                    ax4.plot(seg[:, 0] - cfg.wing_le_x_mm + off_x, seg[:, 1] - cfg.wing_root_z_mm, color="#1D3557", linewidth=1.6)
            ax4.text(off_x + 0.5 * cfg.root_chord_mm, -42, "Kanat Kesiti\n(Spar + Kablo Tuneli + Kaburga)", ha="center", fontsize=7.5, fontweight="bold", color="#1D3557")
            ax4.set_xlim(-55, off_x + cfg.root_chord_mm + 25)
            ax4.set_ylim(-85, 85)
        ax4.text(0, -52, f"PETG Firewall\n({cfg.pusher_mount_mm[0]:.0f}×{cfg.pusher_mount_mm[1]:.0f} M3)", ha="center", fontsize=7.5, fontweight="bold", color="#B34700")
    ax4.set_title("4. ARKA PETG FIREWALL & DETAY KESIT (M3 Delik Deseni + Sogutma Yarigi)", fontsize=9.5, fontweight="bold")
    ax4.set_aspect("equal", adjustable="box")
    ax4.set_facecolor("#F8FAFC")
    ax4.grid(True, linestyle=":", linewidth=0.5, color="#CBD5E1")
    ax4.set_xlabel("mm")
    ax4.set_ylabel("mm")

    fig.tight_layout(rect=(0.0, 0.0, 1.0, 0.96))
    fig.savefig(str(out_png), dpi=150)
    plt.close(fig)


def try_blender_render(cfg: AircraftConfig, asm_stl: Path) -> str | None:
    if not cfg.blender_render:
        return None
    blender_bin = shutil.which("blender")
    if not blender_bin and TOOLING_JSON.is_file():
        try:
            tj = json.loads(TOOLING_JSON.read_text(encoding="utf-8"))
            binfo = tj.get("blender", {})
            if binfo.get("installed") and binfo.get("path"):
                blender_bin = binfo["path"]
        except Exception:
            pass
    if not blender_bin or not Path(blender_bin).is_file():
        cfg.warnings.append("Blender kurulu degil; --blender-render atlandi.")
        return None

    out_png = cfg.out_dir / "beauty_blender.png"
    py_script = cfg.out_dir / "_blender_render.py"
    py_script.write_text(
        f"""import bpy, math
bpy.ops.wm.read_factory_settings(use_empty=True)
bpy.ops.wm.stl_import(filepath=r"{asm_stl}")
obj = bpy.context.selected_objects[0]
bpy.ops.object.origin_set(type='ORIGIN_GEOMETRY', center='BOUNDS')
obj.location = (0, 0, 0)
scale = 1.0 / max(obj.dimensions) * 5.0
obj.scale = (scale, scale, scale)
mat = bpy.data.materials.new("Airframe")
mat.use_nodes = True
mat.node_tree.nodes["Principled BSDF"].inputs["Base Color"].default_value = (0.76, 0.81, 0.88, 1.0)
mat.node_tree.nodes["Principled BSDF"].inputs["Roughness"].default_value = 0.35
obj.data.materials.append(mat)
world = bpy.data.worlds.new("Studio")
bpy.context.scene.world = world
world.use_nodes = True
bg = world.node_tree.nodes.get("Background")
if bg:
    bg.inputs[0].default_value = (0.86, 0.90, 0.95, 1.0)
    bg.inputs[1].default_value = 1.0
bpy.ops.object.light_add(type='SUN', location=(6, -6, 8))
bpy.context.object.data.energy = 3.5
bpy.ops.object.light_add(type='AREA', location=(-5, 4, 4))
bpy.context.object.data.energy = 250.0
bpy.context.object.data.size = 6.0
bpy.ops.object.camera_add(location=(5.5, -5.0, 3.2), rotation=(math.radians(64), 0, math.radians(48)))
bpy.context.scene.camera = bpy.context.object
bpy.context.scene.render.engine = 'BLENDER_EEVEE_NEXT' if 'BLENDER_EEVEE_NEXT' in [e.identifier for e in bpy.types.RenderSettings.bl_rna.properties['engine'].enum_items] else 'BLENDER_EEVEE'
bpy.context.scene.render.resolution_x = 1280
bpy.context.scene.render.resolution_y = 720
bpy.context.scene.render.filepath = r"{out_png}"
bpy.ops.render.render(write_still=True)
""",
        encoding="utf-8",
    )
    try:
        subprocess.run([blender_bin, "--background", "--python", str(py_script)], timeout=120, check=True)
        return str(out_png) if out_png.is_file() else None
    except Exception as exc:
        cfg.warnings.append(f"Blender render hatasi: {exc}")
        return None


# ---------------------------------------------------------------------------
# 10. PRINT & ASSEMBLY GUIDE (BASKI_VE_MONTAJ_REHBERI.md)
# ---------------------------------------------------------------------------

def write_build_guide(
    cfg: AircraftConfig,
    parts: list[dict[str, Any]],
    total_printed_g: float,
    gmsh_res: dict[str, Any],
) -> Path:
    boom_len = round(cfg.boom_x_rear_mm - cfg.boom_x_front_mm, 0)
    span_spar_total = round(cfg.span_mm - 170.0, 0)
    fitted_spar_half = min(0.5 * cfg.span_mm - 160.0, 520.0)
    fitted_spar_total = round(2.0 * fitted_spar_half, 0)
    if span_spar_total > 1000.0:
        half_cut = round(0.5 * span_spar_total, 0)
        main_spar_row = (
            f"| Ana kanat spari (tam aciklik; 1 m stok) | `{cfg.main_spar_od_mm:.0f}×{max(cfg.main_spar_od_mm-2,4):.0f} mm` CF | "
            f"2 + 1 joiner | `2× {half_cut:.0f} mm` + `200 mm` ic joiner (CAD ref govde ici `{fitted_spar_total:.0f} mm` tek parca) |"
        )
    else:
        main_spar_row = (
            f"| Ana kanat spari | `{cfg.main_spar_od_mm:.0f}×{max(cfg.main_spar_od_mm-2,4):.0f} mm` CF | "
            f"1 | `{span_spar_total:.0f} mm` (CAD ref `{fitted_spar_total:.0f} mm`) |"
        )
    spar_fea_note = (
        "\n> **Not (Yuksek Yuk / VTOL):** Agir VTOL (>3 kg) veya `>1.8 m` kanatta `uav_static_fea.py` tarafindan onerilen daha buyuk spar kesitini (or. `16×14 mm` CF) son uretimde esas alin.\n"
        if (cfg.mode == "vtol" or cfg.span_mm >= 1800.0)
        else ""
    )
    hstab_spar_len = round(2.0 * (cfg.boom_y_mm + 14.0), 0)
    clr = cfg.clearances

    def _bed_label(p: dict[str, Any]) -> str:
        if not p["fits_bed_220x220x250"]:
            return "TASIYOR"
        return "OK (Z dik)" if max(p["bbox_mm"]) > 220.0 else "OK"

    upright_parts = [f"`{p['name']}.stl` ({max(p['bbox_mm']):.0f} mm)" for p in parts if p["fits_bed_220x220x250"] and max(p["bbox_mm"]) > 220.0]
    upright_note = (
        "\n> **Tabla Yonelim Notu (`> 220 mm` eksenli parcalar):** Asagidaki parcalar `220×220×250 mm` tablaya **dikey (uzun eksen Z yukari)** yerlestirilerek basilmalidir: "
        + ", ".join(upright_parts)
        + ".\n"
        if upright_parts
        else ""
    )

    rows = "\n".join(
        f"| `{p['name']}.stl` | {p['material']} | {p['bbox_mm'][0]:.0f}×{p['bbox_mm'][1]:.0f}×{p['bbox_mm'][2]:.0f} | "
        f"{_bed_label(p)} | {'EVET' if p['watertight'] else 'HAYIR'} | {p['est_printed_mass_g']:.1f} g |"
        for p in parts
    )

    vtol_block = ""
    if cfg.mode == "vtol":
        vtol_block = (
            f"\n### VTOL 2+2 Kaldirma Bosluk Dogrulamasi\n"
            f"- Kaldirma pervane-kanat boslugu: **{clr['lift_prop_wing_mm']} mm** (hedef >= 18 mm)\n"
            f"- Kaldirma pervane-govde boslugu: **{clr['lift_prop_fuse_mm']} mm** (hedef >= 20 mm)\n"
            f"- Arka kaldirma pervane-itici pervane boslugu: **{clr['lift_prop_pusher_mm']} mm** (hedef >= 25 mm)\n"
            f"- Pervane-pervane boslugu: **{clr['lift_prop_pair_mm']} mm** (hedef >= 25 mm)\n"
            f"- Arka kaldirma pervane-kuyruk boslugu: **{clr['lift_prop_tail_mm']} mm** (hedef >= 15 mm)\n"
        )

    md = f"""# {cfg.name} — Baski ve Montaj Rehberi

**Mod:** `{cfg.mode}` | **Aciklik:** `{cfg.span_mm:.0f} mm` | **Veter:** `{cfg.root_chord_mm:.0f} -> {cfg.tip_chord_mm:.0f} mm` | **Washout:** `{cfg.washout_deg:.1f} deg`
**Profil:** `{cfg.airfoil}` -> `{cfg.tip_airfoil}` (kuyruk `{cfg.tail_airfoil}`) | **Tahmini CG:** `%{cfg.estimated_cg_mac_pct:.1f} MAC`
**Toplam tahmini baski kutlesi (ince cidar LW-PLA + PETG):** **`{total_printed_g:.1f} g`**
**GMSH 3B Sonlu Eleman Agi (`wing_inner_R.msh`):** `{gmsh_res['status']}` — `{gmsh_res['nodes']}` dugum, `{gmsh_res['tetrahedra']}` tetrahedron, min SICN `{gmsh_res['min_sicn']}`

## 1. OrcaSlicer Baski Ayarlari

| Malzeme | Parcalar | Nozul | Katman | Duvar (Wall) | Dolgu (Infill) | X-Y Hole Comp. | Not |
|---|---|---|---|---|---|---|---|
| **LW-PLA** | Govde, kanat, aileron, kuyruk, canopy | 0.4 mm | 0.20 mm | 1 duvar (aktif kopurme ~%50 akis) | %3 cubic (`anchor=0`) | `+0.30 mm` | Spar ve mentese toleransi icin test baskisi alin |
| **PETG** | `firewall_PETG`, `battery_tray_PETG`, `boom_pod_*`{', `vtol_pod_*`' if cfg.mode == 'vtol' else ''} | 0.4 mm | 0.20 mm | 3 duvar | %30 gyroid | `+0.15 mm` | Motor isisina karsi PLA kullanmayin |

## 2. Parca Listesi (220×220×250 mm Tabla & Watertight Denetimi)

| Dosya | Malzeme | Boyut (mm) | Tabla Uyumu | Watertight | Tahmini Baski Kutlesi |
|---|---|---|---:|---:|---:|
{rows}
{upright_note}
## 3. Karbon Fiber Boru Kesim Listesi

| Gorev | Olcu (OD×ID) | Adet | Boy (mm) |
|---|---|---:|---:|
{main_spar_row}
| Ikincil anti-torsiyon spari | `{cfg.sec_spar_od_mm:.0f}×{max(cfg.sec_spar_od_mm-2,2):.0f} mm` CF | 2 | `{round(0.42*cfg.span_mm, 0):.0f} mm` |
| Kuyruk boom (twin boom) | `{cfg.boom_od_mm:.0f}×{max(cfg.boom_od_mm-2,6):.0f} mm` CF | 2 | `{boom_len:.0f} mm` |
| Yatay kuyruk spari | `{cfg.hstab_spar_od_mm:.0f}×{max(cfg.hstab_spar_od_mm-2,2):.0f} mm` CF | 1 | `{hstab_spar_len:.0f} mm` |
| Govde hizalama pimi | `4 mm` CF cubuk | 4 | `20 mm` |
{spar_fea_note}

## 4. Baglanti Elemanlari ve Elektronik Yuvalari

- **M3 pirinc heat-set insert (`5 mm`):** FC (`30.5×30.5` veya `20×20 mm`), PDB (`{cfg.pdb_standoff_mm[0]:.0f}×{cfg.pdb_standoff_mm[1]:.0f} mm`), arka firewall (`4×`), boom/VTOL kelepceleri.
- **Miknatis (`5×3 mm`):** `canopy_hatch` kilidi icin `8×` neodim miknatis.
- **Burun kamera:** `19×19 mm` FPV/EO yuvasi (yanlarda M2 vida deligi).
- **Pil kizagi:** `{cfg.battery_mm[0]:.0f}×{cfg.battery_mm[1]:.0f}×{cfg.battery_mm[2]:.0f} mm` pil icin rayli kizak + `20 mm` cirt kayis yariklari.
- **Itici motor:** `{cfg.pusher_mount_mm[0]:.0f}×{cfg.pusher_mount_mm[1]:.0f} mm` M3 delik deseni (`{cfg.pusher_prop_in:.0f}"` pervane, boom boslugu **`{clr['pusher_prop_boom_mm']} mm`** — limit >= 25 mm).
{vtol_block}
## 5. Montaj Sirasi

1. Govde segmentlerini (`fuse_front`, `fuse_mid`, `fuse_rear`) 4 mm CF hizalama pimleri ve orta viskozite CA ile birlestirin.
2. M3 pirinc insertleri havya ile FC, PDB ve arka firewall kulelerine yerlestirin.
3. Burun kamerasini, `battery_tray_PETG` kizagini, ELRS/VTX modullerini ve ust duz GPS modulunu yuvalarina takip kablolari alt ic kanallardan gecirin.
4. `firewall_PETG` plakasini ve itici motoru 4× M3 cıvata + orta boy threadlocker ile baglayin.
5. Kanat segmentlerini kablo tunelinden servo uzatmalarini gecirerek ana/ikincil sparlar uzerinden yapistirin; `aileron_L/R` yuzeylerini CA/TPU mentese ile takin.
6. `boom_pod_L/R` kelepcelerini kanat altina monte edin; karbon boomlari gecirip H-tail (`hstab`, `elevator`, `vfin`, `rudder`) ve {'VTOL 2+2 kaldirma podlarini' if cfg.mode == 'vtol' else 'arka kuyruk baglantilarini'} hizalayip sikin.
7. Pil kizagini kaydirarak **`CG = %28–%30 MAC`** noktasini dogrulayin; tum pervane yonleri ve kontrol yuzeyi yonlerini ucus oncesi kontrol edin.
"""
    guide_p = cfg.out_dir / "BASKI_VE_MONTAJ_REHBERI.md"
    guide_p.write_text(md, encoding="utf-8")
    return guide_p


# ---------------------------------------------------------------------------
# 11. CLI ENTRYPOINT (EXACT @aero_orch CONTRACT)
# ---------------------------------------------------------------------------

def main() -> None:
    ap = argparse.ArgumentParser(description="Parametrik Sabit Kanat & QuadPlane VTOL 3B CAD Motoru")
    ap.add_argument("--mode", choices=["fixed_wing", "vtol"], default="fixed_wing")
    ap.add_argument("--out-dir", type=Path, required=True)
    ap.add_argument("--name", default="UAV_FixedWing")
    ap.add_argument("--mass-kg", type=float, default=1.8)
    ap.add_argument("--span-m", type=float, default=1.6)
    ap.add_argument("--chord-m", type=float, default=0.21)
    ap.add_argument("--airfoil", default="naca2412")
    ap.add_argument("--tip-airfoil", default="naca2410")
    ap.add_argument("--washout-deg", type=float, default=2.5)
    ap.add_argument("--pusher-prop-in", type=float, default=13.0)
    ap.add_argument("--lift-prop-in", type=float, default=10.0)
    ap.add_argument("--pusher-mount-mm", default="19x25")
    ap.add_argument("--lift-mount-mm", default="19x19")
    ap.add_argument("--battery-mm", default="145x44x44")
    ap.add_argument("--payload-g", type=float, default=500.0)
    ap.add_argument("--spec-json", type=Path, default=None)
    ap.add_argument("--blender-render", action="store_true")
    args = ap.parse_args()

    # Optional spec-json merging (explicit CLI flags override spec defaults when provided)
    spec: dict[str, Any] = {}
    if args.spec_json and args.spec_json.is_file():
        spec = json.loads(args.spec_json.read_text(encoding="utf-8"))

    root_chord_mm = float(spec.get("root_chord_mm", args.chord_m * 1000.0))
    tip_chord_mm = float(spec.get("tip_chord_mm", root_chord_mm * 0.74))
    bat_mm = parse_triplet(args.battery_mm, (145.0, 44.0, 44.0))
    if "battery_mm" in spec and args.battery_mm == "145x44x44":
        bm = spec["battery_mm"]
        if isinstance(bm, (list, tuple)) and len(bm) == 3:
            bat_mm = (float(bm[0]), float(bm[1]), float(bm[2]))
        elif isinstance(bm, str):
            bat_mm = parse_triplet(bm, bat_mm)

    cfg = AircraftConfig(
        mode=args.mode,
        name=args.name,
        out_dir=args.out_dir.resolve(),
        mass_kg=args.mass_kg,
        span_mm=args.span_m * 1000.0,
        root_chord_mm=root_chord_mm,
        tip_chord_mm=tip_chord_mm,
        airfoil=args.airfoil,
        tip_airfoil=args.tip_airfoil,
        washout_deg=args.washout_deg,
        pusher_prop_in=args.pusher_prop_in,
        lift_prop_in=args.lift_prop_in,
        pusher_mount_mm=parse_pair(args.pusher_mount_mm, (19.0, 25.0)),
        lift_mount_mm=parse_pair(args.lift_mount_mm, (19.0, 19.0)),
        battery_mm=bat_mm,
        pdb_mm=parse_pair(str(spec.get("pdb_mm", "75x55")), (75.0, 55.0)),
        pdb_standoff_mm=parse_pair(str(spec.get("standoff_mm", "65x45")), (65.0, 45.0)),
        main_spar_od_mm=min(float(spec.get("spar_od_mm", 10.0)), max(8.0, 0.08 * root_chord_mm - 2.0)),
        payload_g=args.payload_g,
        blender_render=args.blender_render,
    )

    print(f"[CAD] {cfg.name} ({cfg.mode}) — span={cfg.span_mm:.0f}mm, chord={cfg.root_chord_mm:.0f}/{cfg.tip_chord_mm:.0f}mm")
    solve_layout(cfg)
    print(f"[LAYOUT] fuse={cfg.fuse_len_mm:.0f}x{cfg.fuse_w_mm:.0f}x{cfg.fuse_h_mm:.0f}mm, splits={cfg.fuse_splits_mm}, CG={cfg.estimated_cg_mac_pct}% MAC")
    print(f"[CLEARANCE] {cfg.clearances}")

    up_r, lo_r, src_r = load_airfoil_upper_lower(cfg.airfoil, 36)
    up_t, lo_t, src_t = load_airfoil_upper_lower(cfg.tip_airfoil, 36)
    print(f"[AIRFOIL] root={src_r}, tip={src_t}")

    print("[BUILD] Fuselage + internal bays + battery tray + firewall...")
    p_fuse, r_fuse = build_fuselage_and_internals(cfg)
    print("[BUILD] Ribbed high wing + dual spar sleeves + ailerons...")
    p_wing, r_wing = build_wing_and_ailerons(cfg, up_r, lo_r, up_t, lo_t)
    print("[BUILD] Twin carbon booms + PETG pods" + (" + VTOL 2+2 pods..." if cfg.mode == "vtol" else "..."))
    p_boom, r_boom = build_booms_and_vtol_pods(cfg)
    print("[BUILD] H-tail empennage (hstab/elevator/vfin/rudder)...")
    p_tail, r_tail = build_empennage(cfg)

    printable = {**p_fuse, **p_wing, **p_boom, **p_tail}
    refs = {**r_fuse, **r_wing, **r_boom, **r_tail}

    print(f"[EXPORT] Exporting {len(printable)} printable parts + ASSEMBLY + gmsh mesh...")
    part_records, total_printed_g, gmsh_res, meshes_printable = export_and_audit(cfg, printable, refs)

    out_4view = cfg.out_dir / "4view.png"
    out_cut = cfg.out_dir / "internal_cutaway.png"
    print("[RENDER] Generating 4view.png and internal_cutaway.png...")
    render_4view(cfg, meshes_printable, refs, out_4view)
    render_internal_cutaway(cfg, meshes_printable, refs, out_cut)
    blender_png = try_blender_render(cfg, cfg.out_dir / "ASSEMBLY.stl")

    guide_p = write_build_guide(cfg, part_records, total_printed_g, gmsh_res)

    all_wt = all(p["watertight"] for p in part_records)
    status = "PASS" if (cfg.clearances["all_ok"] and all_wt and gmsh_res["status"] == "OK") else "REVIEW"
    report = {
        "mode": cfg.mode,
        "name": cfg.name,
        "tag": "[GERCEK CAD + ANALITIK KUTLE]",
        "status": status,
        "airfoil_sources": {"root": src_r, "tip": src_t},
        "dimensions_mm": {
            "span_mm": round(cfg.span_mm, 1),
            "root_chord_mm": round(cfg.root_chord_mm, 1),
            "tip_chord_mm": round(cfg.tip_chord_mm, 1),
            "mac_mm": round(cfg.mac_mm, 1),
            "fuse_len_mm": round(cfg.fuse_len_mm, 1),
            "fuse_w_mm": round(cfg.fuse_w_mm, 1),
            "fuse_h_mm": round(cfg.fuse_h_mm, 1),
            "boom_y_mm": round(cfg.boom_y_mm, 1),
            "cg_mac_pct": cfg.estimated_cg_mac_pct,
        },
        "parts": part_records,
        "all_watertight": all_wt,
        "total_printed_mass_g": total_printed_g,
        "clearances": cfg.clearances,
        "gmsh_mesh": gmsh_res,
        "renders": {
            "4view": str(out_4view),
            "internal_cutaway": str(out_cut),
            "blender": blender_png,
        },
        "guide": str(guide_p),
        "warnings": cfg.warnings,
    }
    rep_p = cfg.out_dir / "cad_report.json"
    rep_p.write_text(json.dumps(report, indent=2, ensure_ascii=False), encoding="utf-8")

    print(f"[DONE] status={status} | parts={len(part_records)} | all_watertight={all_wt} | mass={total_printed_g}g | gmsh={gmsh_res}")
    print(f"[REPORT] {rep_p}")


if __name__ == "__main__":
    main()
