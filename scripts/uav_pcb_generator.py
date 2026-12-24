#!/usr/bin/env python3
"""
[ANALITIK ON HESAP] Parametric UAV PDB / Carrier PCB Generator (KiCad 8/9/10 compatible).

Supports fixed_wing, multirotor (4/6/8 motors), and vtol platforms:
  1. Real IPC-2221 / IPC-2152 double-layer (F.Cu + B.Cu) 2 oz copper busbar sizing,
     thermal/current stitching via array (0.4 mm drill / 0.8 mm pad), Joule I^2*R
     loss, voltage drop (V & %), and parallel 2512 shunt sizing for INA226 headroom.
  2. Complete valid KiCad 8/9/10 files (project .kicad_pro, wired .kicad_sch with
     orthogonal wires / embedded lib_symbols / PWR_FLAGs, and .kicad_pcb with
     Edge.Cuts, 4x M3 NPTH standoffs, F.Cu+B.Cu busbar zones & segments, stitching
     vias, SMD/THT pads, silkscreen & polarity marks).
  3. Real kicad-cli ERC / DRC / Gerber+Excellon .zip when installed; otherwise
     exports clean <name>_outline.dxf + Gerber-ready summary honestly stating
     kicad-cli DRC/Gerber pending (never fabricates DRC=0).
  4. Production deliverables: <name>_BOM.csv (with real TR supplier alternatives),
     <name>_CPL.csv, <name>_layout.png (F.Cu + B.Cu 2-panel), <name>_schematic_diagram.png,
     and pcb_report.json.
"""
from __future__ import annotations

import argparse
import csv
import glob
import json
import math
import os
import shutil
import subprocess
import uuid
import zipfile
from dataclasses import dataclass, field
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyBboxPatch, Polygon as MplPolygon, Rectangle
import numpy as np

try:
    import ezdxf
    HAS_EZDXF = True
except ImportError:
    HAS_EZDXF = False


SKILL_ROOT = Path(__file__).resolve().parent.parent
TOOLING_STATUS_PATH = SKILL_ROOT / "data" / "tooling_status.json"
KICAD_NS = uuid.UUID("a4b8f19c-2e6d-4f08-9a57-33c18c52b910")


def det_uuid(key: str) -> str:
    return str(uuid.uuid5(KICAD_NS, key))


def sexp_str(val: str) -> str:
    escaped = val.replace("\\", "\\\\").replace('"', '\\"').replace("\n", "\\n")
    return f'"{escaped}"'


def parse_pair(text: str, label: str) -> tuple[float, float]:
    clean = text.lower().replace("mm", "").replace(" ", "").replace("×", "x")
    parts = clean.split("x")
    if len(parts) != 2:
        raise ValueError(f"Invalid {label} format '{text}'; expected WxH (e.g. 30.5x30.5)")
    return float(parts[0]), float(parts[1])


def check_sexp_balance(text: str, label: str) -> None:
    depth = 0
    in_str = False
    esc = False
    for ch in text:
        if in_str:
            if esc:
                esc = False
            elif ch == "\\":
                esc = True
            elif ch == '"':
                in_str = False
            continue
        if ch == '"':
            in_str = True
        elif ch == "(":
            depth += 1
        elif ch == ")":
            depth -= 1
            if depth < 0:
                raise ValueError(f"Unbalanced ')' in {label}")
    if in_str:
        raise ValueError(f"Unterminated string in {label}")
    if depth != 0:
        raise ValueError(f"Unbalanced parentheses in {label}: depth={depth}")


# =============================================================================
# Data Models
# =============================================================================

@dataclass
class PadDef:
    num: str
    pad_type: str       # "smd", "thru_hole", "np_thru_hole"
    shape: str          # "rect", "roundrect", "circle", "oval"
    x: float            # local mm (Y-up)
    y: float            # local mm (Y-up)
    w: float            # mm
    h: float            # mm
    net: str = ""
    drill: float = 0.0
    layers: str = '"F.Cu" "F.Paste" "F.Mask"'
    rot: float = 0.0


@dataclass
class Component:
    ref: str
    value: str
    package: str
    kicad_fp: str
    category: str
    mpn: str
    manufacturer: str
    tr_supplier_1: str
    tr_supplier_2: str
    est_usd: float
    est_try: float
    notes: str
    x: float            # board mm, origin center, Y-up
    y: float            # board mm, origin center, Y-up
    rot: float = 0.0    # deg CCW
    layer: str = "F.Cu"
    body_w: float = 3.0
    body_h: float = 2.0
    courtyard_pad: float = 0.35
    pads: list[PadDef] = field(default_factory=list)
    populate: bool = True
    bom_include: bool = True
    cpl_include: bool = True
    polarity_mark: tuple[float, float, str] | None = None  # local (x, y, text)
    silk_label: str = ""


@dataclass
class ZoneDef:
    name: str
    net: str
    layer: str          # "F.Cu" or "B.Cu"
    x0: float           # board mm
    y0: float
    x1: float
    y1: float
    priority: int = 0
    clearance: float = 0.35


@dataclass
class TrackDef:
    net: str
    layer: str
    x1: float
    y1: float
    x2: float
    y2: float
    width: float


@dataclass
class ViaDef:
    net: str
    x: float
    y: float
    drill: float = 0.4
    size: float = 0.8


@dataclass
class ShuntSpec:
    count: int
    unit_mohm: float
    unit_w: float
    eff_mohm: float
    peak_loss_w: float
    cont_loss_w: float
    peak_mv: float
    mpn: str


@dataclass
class IPC2152Result:
    copper_oz: float
    copper_um: float
    layers: int
    peak_current_a: float
    cont_current_a: float
    voltage_v: float
    max_dt_c: float
    busbar_width_ipc2221_per_layer_mm: float
    busbar_width_mm: float
    total_equiv_width_mm: float
    busbar_length_mm: float
    r_bus_one_rail_mohm: float
    r_bus_roundtrip_mohm: float
    via_drill_mm: float
    via_pad_mm: float
    via_ampacity_a: float
    via_count_per_rail: int
    via_count: int
    via_array_resistance_mohm: float
    copper_loss_w: float
    copper_loss_cont_w: float
    voltage_drop_v: float
    voltage_drop_pct: float
    voltage_drop_cont_v: float
    voltage_drop_cont_pct: float
    delta_t_c: float
    delta_t_conv_cont_c: float
    delta_t_conv_peak_c: float
    shunt: ShuntSpec
    total_loss_w: float
    esc_pad_w_mm: float
    esc_pad_h_mm: float
    esc_wire_awg: int
    main_wire_awg: int


# =============================================================================
# 1. Real IPC-2221 / IPC-2152 + Shunt + Thermal Calculations
# =============================================================================

def calc_wire_awg(current_a: float) -> int:
    if current_a <= 11.0:
        return 20
    if current_a <= 18.0:
        return 18
    if current_a <= 26.0:
        return 16
    if current_a <= 42.0:
        return 14
    if current_a <= 65.0:
        return 12
    if current_a <= 95.0:
        return 10
    if current_a <= 135.0:
        return 8
    return 6


def choose_shunt(peak_a: float, cont_a: float) -> ShuntSpec:
    # Target INA226 max shunt voltage <= 81.92 mV (aim <= 65 mV at peak for margin)
    # Use parallel 2512 3W precision 1 mOhm shunts (e.g. WSLP25121L000FEA / Bourns CRA2512)
    # or 0.5 mOhm 3W (WSLP2512R0005FEA) at very high currents.
    if peak_a <= 55.0:
        count, unit_mohm, unit_w = 1, 1.0, 3.0
        mpn = "WSLP25121L000FEA"
    elif peak_a <= 95.0:
        count, unit_mohm, unit_w = 2, 1.0, 3.0
        mpn = "WSLP25121L000FEA"
    elif peak_a <= 145.0:
        count, unit_mohm, unit_w = 3, 1.0, 3.0
        mpn = "WSLP25121L000FEA"
    else:
        count, unit_mohm, unit_w = 4, 0.5, 3.0
        mpn = "WSLP2512R0005FEA"

    eff_mohm = unit_mohm / count
    eff_ohm = eff_mohm * 1e-3
    peak_loss_w = (peak_a ** 2) * eff_ohm
    cont_loss_w = (cont_a ** 2) * eff_ohm
    peak_mv = peak_a * eff_mohm
    return ShuntSpec(
        count=count,
        unit_mohm=unit_mohm,
        unit_w=unit_w,
        eff_mohm=round(eff_mohm, 4),
        peak_loss_w=round(peak_loss_w, 3),
        cont_loss_w=round(cont_loss_w, 3),
        peak_mv=round(peak_mv, 2),
        mpn=mpn,
    )


def ipc2221_width_mm(current_a: float, copper_oz: float, dt_c: float, external: bool = True) -> float:
    k = 0.048 if external else 0.024
    b = 0.44
    c = 0.725
    t_mil = copper_oz * 1.378  # 1 oz ≈ 1.378 mil (35 um)
    a_mil2 = (max(current_a, 0.1) / (k * (max(dt_c, 1.0) ** b))) ** (1.0 / c)
    w_mil = a_mil2 / t_mil
    return w_mil * 0.0254


def calc_ipc2152(
    peak_current_a: float,
    cont_current_a: float,
    cells: int,
    n_motors: int,
    copper_oz: float = 2.0,
    max_dt_c: float = 20.0,
    busbar_length_mm: float = 42.0,
) -> tuple[IPC2152Result, list[str]]:
    warnings: list[str] = []
    layers = 2
    copper_um = copper_oz * 35.0
    t_m = copper_um * 1e-6
    voltage_v = cells * 3.7  # nominal LiPo/Li-Ion voltage

    # Double-layer F.Cu + B.Cu parallel busbars:
    # Account for stacked-plane thermal coupling (derating 0.85 vs ideal 2x splitting)
    # and IPC-2152 board thermal spreading benefit (typically ~1.18x higher ampacity
    # than isolated IPC-2221 narrow-trace baseline for wide 2 oz pours on 1.6mm FR4).
    # Net effective current per layer = I / (2 * 0.85) = I / 1.70 (conservative!).
    coupling_derate = 0.85
    i_per_layer_2221 = peak_current_a / float(layers)
    w_2221_per_layer = ipc2221_width_mm(i_per_layer_2221, copper_oz, max_dt_c, external=True)

    # IPC-2152 design sizing on coupled 2-layer external copper:
    # Use I_eff_layer = peak / (2 * 0.85) on IPC-2152 effective spreading multiplier
    # (1.15x ampacity on 1.6mm FR4 w/ adjacent GND plane).
    # Practical minimum busbar width = 8.0 mm for mechanical pad strength.
    ipc2152_spread_gain = 1.15
    i_design_layer = peak_current_a / (layers * coupling_derate * ipc2152_spread_gain)
    w_bus_raw = ipc2221_width_mm(i_design_layer, copper_oz, max_dt_c, external=True)
    # Ensure width is at least 90% of nominal half-split IPC-2221 and >= 8.0 mm, rounded to 0.5 mm
    w_bus_mm = math.ceil(max(w_bus_raw, w_2221_per_layer * 0.90, 8.0) * 2.0) / 2.0
    total_equiv_w_mm = w_bus_mm * layers

    # Solve effective IPC-2152 delta-T at the selected width & peak current:
    # From I = k * dT^0.44 * A^0.725 => dT = (I / (k * A^0.725))^(1/0.44)
    t_mil = copper_oz * 1.378
    a_mil2_layer = (w_bus_mm / 0.0254) * t_mil
    i_layer_eff = peak_current_a / (layers * coupling_derate * ipc2152_spread_gain)
    dt_ipc2152 = (i_layer_eff / (0.048 * (a_mil2_layer ** 0.725))) ** (1.0 / 0.44)

    # Resistance at elevated copper temperature (T_amb 25C + dt_ipc2152)
    rho_20 = 1.724e-8
    t_op = 25.0 + dt_ipc2152
    rho_op = rho_20 * (1.0 + 0.00393 * (t_op - 20.0))
    l_m = busbar_length_mm * 1e-3
    w_m = w_bus_mm * 1e-3
    r_one_rail_ohm = rho_op * l_m / (layers * w_m * t_m)
    r_roundtrip_ohm = 2.0 * r_one_rail_ohm  # VBAT path + GND return path

    # Stitching via array: 0.4 mm drill, 0.8 mm pad, 25 um copper plating
    via_drill_mm = 0.4
    via_pad_mm = 0.8
    plating_um = 25.0
    r_outer = (via_drill_mm * 0.5) * 1e-3
    r_inner = max(r_outer - plating_um * 1e-6, 1e-5)
    a_via_m2 = math.pi * (r_outer ** 2 - r_inner ** 2)
    a_via_mil2 = a_via_m2 / (0.0254e-3 ** 2)
    # Conservative internal-barrel ampacity at max_dt_c (IPC-2152/2221 internal k=0.024)
    via_ampacity_a = 0.024 * (max_dt_c ** 0.44) * (a_via_mil2 ** 0.725)
    # Size vias so worst-case 55% of peak current transfers between F.Cu & B.Cu cleanly
    via_count_per_rail = max(14, math.ceil((peak_current_a * 0.55) / via_ampacity_a) + 4)
    # 3 stitched power rail zones: VBAT_IN, VBAT, GND
    via_count_total = via_count_per_rail * 3
    h_pcb_m = 1.46e-3  # FR4 core between F.Cu & B.Cu for 1.6 mm board w/ 2 oz copper
    r_single_via_ohm = rho_op * h_pcb_m / a_via_m2
    r_via_array_mohm = (r_single_via_ohm / via_count_per_rail) * 1e3

    # Busbar Joule loss & voltage drop (peak & continuous)
    copper_loss_peak_w = (peak_current_a ** 2) * r_roundtrip_ohm
    copper_loss_cont_w = (cont_current_a ** 2) * r_roundtrip_ohm
    v_drop_peak_v = peak_current_a * r_roundtrip_ohm
    v_drop_peak_pct = 100.0 * v_drop_peak_v / max(voltage_v, 0.1)
    v_drop_cont_v = cont_current_a * r_roundtrip_ohm
    v_drop_cont_pct = 100.0 * v_drop_cont_v / max(voltage_v, 0.1)

    # Shunt array selection & loss
    shunt = choose_shunt(peak_current_a, cont_current_a)
    total_loss_peak_w = copper_loss_peak_w + shunt.peak_loss_w

    # Honest natural-convection + radiation check (h ≈ 12 W/(m^2*K), 2 faces + 30% FR4 spreading)
    h_conv = 12.0
    a_cool_m2 = 2.0 * (2.0 * w_m) * l_m * 1.30  # both VBAT & GND corridors, top+bottom
    dt_conv_cont = copper_loss_cont_w / max(h_conv * a_cool_m2, 1e-5)
    dt_conv_peak = copper_loss_peak_w / max(h_conv * a_cool_m2, 1e-5)

    # Engineering warnings
    if dt_conv_peak > max_dt_c * 1.8:
        warnings.append(
            f"Sustained {peak_current_a:.0f}A (>30 s) in still air yields ~{dt_conv_peak:.1f}C rise "
            f"(IPC-2152 burst design {dt_ipc2152:.1f}C, continuous {cont_current_a:.0f}A ~{dt_conv_cont:.1f}C). "
            f"Consider 3 oz copper or exposed solder-mask busbar tinning for continuous high load."
        )
    if cells == 3:
        warnings.append(
            "3S LiPo (9.0-12.6V) leaves <1.2V headroom for the 9V VTX buck regulator below ~10.2V; "
            "use a low-dropout/buck-boost 9V stage or 4S-6S pack for constant 9V VTX."
        )
    if shunt.peak_loss_w > shunt.count * shunt.unit_w * 0.75:
        warnings.append(
            f"Shunt peak dissipation {shunt.peak_loss_w:.2f}W approaches {shunt.count}x{shunt.unit_w:.0f}W limit."
        )
    if v_drop_peak_pct > 2.0:
        warnings.append(f"Peak copper V-drop {v_drop_peak_pct:.2f}% exceeds 2.0% target.")

    per_esc_peak = peak_current_a / max(n_motors, 1)
    esc_pad_w = round(max(3.5, min(6.5, 2.5 + per_esc_peak * 0.08)), 1)
    esc_pad_h = round(max(5.0, min(8.5, 3.8 + per_esc_peak * 0.10)), 1)
    esc_awg = calc_wire_awg(per_esc_peak * 0.75)
    # Main battery wire sized from max(cont, 0.80 * peak) and NEVER thinner than esc_wire_awg
    main_awg = min(esc_awg, calc_wire_awg(max(cont_current_a, peak_current_a * 0.80)))

    res = IPC2152Result(
        copper_oz=copper_oz,
        copper_um=copper_um,
        layers=layers,
        peak_current_a=round(peak_current_a, 2),
        cont_current_a=round(cont_current_a, 2),
        voltage_v=round(voltage_v, 2),
        max_dt_c=round(max_dt_c, 1),
        busbar_width_ipc2221_per_layer_mm=round(w_2221_per_layer, 2),
        busbar_width_mm=round(w_bus_mm, 2),
        total_equiv_width_mm=round(total_equiv_w_mm, 2),
        busbar_length_mm=round(busbar_length_mm, 1),
        r_bus_one_rail_mohm=round(r_one_rail_ohm * 1e3, 4),
        r_bus_roundtrip_mohm=round(r_roundtrip_ohm * 1e3, 4),
        via_drill_mm=via_drill_mm,
        via_pad_mm=via_pad_mm,
        via_ampacity_a=round(via_ampacity_a, 2),
        via_count_per_rail=via_count_per_rail,
        via_count=via_count_total,
        via_array_resistance_mohm=round(r_via_array_mohm, 4),
        copper_loss_w=round(copper_loss_peak_w, 3),
        copper_loss_cont_w=round(copper_loss_cont_w, 3),
        voltage_drop_v=round(v_drop_peak_v, 4),
        voltage_drop_pct=round(v_drop_peak_pct, 3),
        voltage_drop_cont_v=round(v_drop_cont_v, 4),
        voltage_drop_cont_pct=round(v_drop_cont_pct, 3),
        delta_t_c=round(dt_ipc2152, 2),
        delta_t_conv_cont_c=round(dt_conv_cont, 1),
        delta_t_conv_peak_c=round(dt_conv_peak, 1),
        shunt=shunt,
        total_loss_w=round(total_loss_peak_w, 3),
        esc_pad_w_mm=esc_pad_w,
        esc_pad_h_mm=esc_pad_h,
        esc_wire_awg=esc_awg,
        main_wire_awg=main_awg,
    )
    return res, warnings


# =============================================================================
# 2. Parametric Board Floorplan, Footprints, Copper Zones, Tracks & Vias
# =============================================================================

def yageo_mpn(val: str, tol: str = "J") -> str:
    clean = val.split("_")[0].strip().upper()
    if "." in clean and "K" in clean:
        base, rest = clean.split("K")[0], clean.split("K")[1]
        a, b = base.split(".")
        code = f"{a}K{b}"
    elif clean.endswith("K"):
        code = clean
    elif clean.endswith("R"):
        code = clean
    else:
        code = clean
    return f"RC0603{tol}R-07{code}L"


def make_sm_2pin_pads(pitch: float, pw: float, ph: float, net1: str, net2: str,
                      vertical: bool = False) -> list[PadDef]:
    if vertical:
        return [
            PadDef("1", "smd", "roundrect", 0.0, pitch / 2.0, pw, ph, net1),
            PadDef("2", "smd", "roundrect", 0.0, -pitch / 2.0, pw, ph, net2),
        ]
    return [
        PadDef("1", "smd", "roundrect", -pitch / 2.0, 0.0, pw, ph, net1),
        PadDef("2", "smd", "roundrect", pitch / 2.0, 0.0, pw, ph, net2),
    ]


def make_soic8_ep_pads(nets: list[str]) -> list[PadDef]:
    # LMR33630ADDAR / SOIC-8-EP (pitch 1.27 mm, row spacing 5.4 mm, exposed pad)
    pads: list[PadDef] = []
    xs = [-1.905, -0.635, 0.635, 1.905]
    # Pins 1..4 bottom row (left->right), 5..8 top row (right->left)
    for i, x in enumerate(xs):
        pads.append(PadDef(str(i + 1), "smd", "roundrect", x, -2.55, 0.65, 1.55, nets[i]))
    for i, x in enumerate(reversed(xs)):
        pads.append(PadDef(str(i + 5), "smd", "roundrect", x, 2.55, 0.65, 1.55, nets[i + 4]))
    # Pin 9 exposed pad -> GND
    pads.append(PadDef("9", "smd", "rect", 0.0, 0.0, 3.1, 2.4, "GND"))
    return pads


def make_msop10_pads(nets: list[str]) -> list[PadDef]:
    # INA226AIDGSR VSSOP-10 / MSOP-10 (pitch 0.5 mm, row spacing 4.4 mm)
    pads: list[PadDef] = []
    ys_left = [1.0, 0.5, 0.0, -0.5, -1.0]
    for i, y in enumerate(ys_left):
        pads.append(PadDef(str(i + 1), "smd", "roundrect", -2.2, y, 1.35, 0.30, nets[i]))
    for i, y in enumerate(reversed(ys_left)):
        pads.append(PadDef(str(i + 6), "smd", "roundrect", 2.2, y, 1.35, 0.30, nets[i + 5]))
    return pads


def make_sot23_5_pads(nets: list[str]) -> list[PadDef]:
    return [
        PadDef("1", "smd", "roundrect", -1.1, 0.95, 1.1, 0.60, nets[0]),
        PadDef("2", "smd", "roundrect", -1.1, 0.0, 1.1, 0.60, nets[1]),
        PadDef("3", "smd", "roundrect", -1.1, -0.95, 1.1, 0.60, nets[2]),
        PadDef("4", "smd", "roundrect", 1.1, -0.95, 1.1, 0.60, nets[3]),
        PadDef("5", "smd", "roundrect", 1.1, 0.95, 1.1, 0.60, nets[4]),
    ]


def make_tht_row_pads(n: int, pitch: float, nets: list[str], drill: float = 0.85,
                      pad_d: float = 1.65, vertical: bool = False) -> list[PadDef]:
    pads: list[PadDef] = []
    span = (n - 1) * pitch
    for i in range(n):
        off = -span / 2.0 + i * pitch
        px, py = (0.0, off) if vertical else (off, 0.0)
        shape = "rect" if i == 0 else "circle"
        pads.append(PadDef(str(i + 1), "thru_hole", shape, px, py, pad_d, pad_d,
                           nets[i], drill=drill, layers="*.Cu *.Mask"))
    return pads


def build_board_design(
    name: str,
    platform: str,
    cells: int,
    n_motors: int,
    n_servos: int,
    connector: str,
    ipc: IPC2152Result,
    board_mm_override: tuple[float, float] | None,
    standoff_mm: tuple[float, float],
) -> dict[str, Any]:
    warnings: list[str] = []
    sx, sy = standoff_mm

    # TVS & Bulk cap ratings
    if cells <= 4:
        tvs_val, tvs_mpn = "SMBJ24A", "SMBJ24A"
        cap_v, cap_mpn = 35, "EEU-FR1V102"
        vbat_led_r = "4.7k" if cells == 3 else "6.8k"
    elif cells <= 6:
        tvs_val, tvs_mpn = "SMBJ36A", "SMBJ36A"
        cap_v, cap_mpn = 35, "EEU-FR1V102"
        vbat_led_r = "10k"
    else:
        tvs_val, tvs_mpn = "SMBJ48A", "SMBJ48A"
        cap_v, cap_mpn = 50, "EEU-FR1H102"
        vbat_led_r = "15k"

    extra_bulk = ipc.peak_current_a >= 75.0
    use_servo_cap = n_servos > 0

    # Dynamic board sizing ensuring ZERO overlap between:
    #   - Top Avionics Strip (U2 5V Buck, U3 9V Buck, D4 LED)
    #   - Central Double-Layer Power Core (VBAT_IN / Shunts / VBAT upper + GND lower + zero-crossing ESC pads!)
    #   - Bottom Avionics Strip (U4 3.3V LDO, U1 INA226, J3 FC, J5 VTX, J4 PWM bank)
    #   - 4x M3 NPTH standoffs (sx x sy) sitting clear of BOTH avionics strips!
    sh_n = ipc.shunt.count
    esc_col_pitch = max(ipc.esc_pad_w_mm + 2.8, 7.6)
    n_esc_cols = max(1, n_motors)
    esc_span_w = n_esc_cols * esc_col_pitch + 2.5

    # Left power section: J1 (XT60/90) + D1/C1/C2 straddling y=0 + Shunt bank R1* + C3/C4
    j1_x_off = 9.5 if connector == "XT90" else 8.5
    left_power_w = j1_x_off + (12.5 if connector == "XT90" else 11.5) + (11.5 if extra_bulk else 9.0) + 12.0 + 10.5
    min_w_power = left_power_w + esc_span_w + (18.0 if n_motors >= 6 else 10.0)

    n_pwm_tot = n_motors + n_servos
    j4_w_est = max(8.0, n_pwm_tot * 2.54 + 1.2)
    # Bottom avionics needs: margin + U4(14) + U1(22) + J3(14) + J5(11) + CSRV(6) + J4 + margin
    min_w_bot = 8.0 + 14.0 + 22.0 + 14.0 + 11.0 + (6.5 if use_servo_cap else 2.0) + j4_w_est + 6.0
    # Top avionics needs two wide non-overlapping buck blocks (~40 mm each) + D4 gap (~12 mm)
    min_w_top = 104.0

    min_w = max(min_w_power, min_w_bot, min_w_top, sx + 22.0)
    min_w = math.ceil(min_w / 2.0) * 2.0

    # Vertical stack:
    #   bottom strip = 14.0 mm, power core half-height >= max(ipc_zone_h, shunt_top, sy/2 + 4.5), top strip = 14.5 mm
    shunt_top_req = 4.0 + sh_n * 4.8 + 2.0
    # Make sure M3 holes clear both top and bottom strips cleanly (pad + 3.2mm keepout)
    min_core_half_for_standoff = sy / 2.0 + 5.2
    bus_target_h = max(12.0, min(ipc.busbar_width_mm, 30.0)) if ipc.peak_current_a >= 100 else max(11.5, ipc.busbar_width_mm)
    core_half = max(bus_target_h + 2.5, shunt_top_req, min_core_half_for_standoff, 19.5)
    min_h = math.ceil((2.0 * core_half + 29.0) / 2.0) * 2.0

    if board_mm_override:
        bw, bh = board_mm_override
        if bw < min_w - 1.0 or bh < min_h - 1.0:
            warnings.append(
                f"Requested --board-mm {bw:.1f}x{bh:.1f} is tighter than recommended "
                f"{min_w:.0f}x{min_h:.0f} mm; auto-expanding minimally to prevent overlaps."
            )
            bw = max(bw, min_w)
            bh = max(bh, min_h)
    else:
        bw, bh = min_w, min_h

    if sx > bw - 10.0 or sy > bh - 10.0:
        bw = max(bw, sx + 12.0)
        bh = max(bh, sy + 12.0)
        warnings.append(f"Expanded board to {bw:.1f}x{bh:.1f} mm to fit standoff pattern {sx:.1f}x{sy:.1f} mm.")

    hx = sx / 2.0
    hy = sy / 2.0
    hw = bw / 2.0
    hh = bh / 2.0

    # Avionics strip centers
    top_y = hh - 8.2
    bot_y = -hh + 8.0
    # Power core zone boundaries (leaving 14.5 mm strips top & bottom)
    core_y_max = hh - 15.2
    actual_zone_h = max(10.0, core_y_max - 1.4)

    comps: list[Component] = []
    zones: list[ZoneDef] = []
    tracks: list[TrackDef] = []
    vias: list[ViaDef] = []

    # 1. Mounting Holes (H1..H4) - exact match to CAD standoff pattern
    hole_coords = [(-hx, hy), (hx, hy), (hx, -hy), (-hx, -hy)]
    for i, (mx, my) in enumerate(hole_coords, 1):
        comps.append(Component(
            ref=f"H{i}", value="M3_NPTH", package="MountingHole_3.2mm_M3",
            kicad_fp="MountingHole:MountingHole_3.2mm_M3", category="Mechanical",
            mpn="NPTH_3.2MM", manufacturer="PCB",
            tr_supplier_1="PCB Fab", tr_supplier_2="Robotistan (M3 standoff)",
            est_usd=0.0, est_try=0.0,
            notes=f"M3 standoff hole ({sx:.1f}x{sy:.1f} mm pattern)",
            x=mx, y=my, body_w=6.0, body_h=6.0, courtyard_pad=0.1,
            pads=[PadDef("", "np_thru_hole", "circle", 0.0, 0.0, 3.2, 3.2, "", drill=3.2, layers="*.Cu *.Mask")],
            bom_include=False, cpl_include=False, silk_label="",
        ))

    def avoids_holes(x: float, y: float, w: float, h: float, pad: float = 0.8) -> bool:
        for mx, my in hole_coords:
            if abs(x - mx) < (w / 2.0 + 3.1 + pad) and abs(y - my) < (h / 2.0 + 3.1 + pad):
                return False
        return True

    # 2. Power Entry J1 (XT60 or XT90 straddling y=0 on Left Edge!)
    j1_x = -hw + j1_x_off
    j1_y = 0.0
    if connector == "XT90":
        j1_pitch, j1_drill, j1_pad, j1_bw, j1_bh = 11.2, 4.5, 8.2, 11.5, 22.0
        j1_mpn, j1_fp, j1_usd, j1_try = "XT90PW-M", "Connector_Amass:AMASS_XT90PW-M_1x02_P10.0mm_Horizontal", 1.80, 68.0
    else:
        j1_pitch, j1_drill, j1_pad, j1_bw, j1_bh = 8.4, 3.5, 6.4, 9.6, 17.5
        j1_mpn, j1_fp, j1_usd, j1_try = "XT60PW-M", "Connector_Amass:AMASS_XT60PW-M_1x02_P7.2mm_Horizontal", 0.95, 36.0

    comps.append(Component(
        ref="J1", value=f"{connector}-M", package=j1_mpn, kicad_fp=j1_fp,
        category="Connector", mpn=j1_mpn, manufacturer="Amass",
        tr_supplier_1="Robocombo", tr_supplier_2="Robotistan",
        est_usd=j1_usd, est_try=j1_try,
        notes=f"Main battery input, {ipc.main_wire_awg} AWG",
        x=j1_x, y=j1_y, body_w=j1_bw, body_h=j1_bh, courtyard_pad=0.5,
        pads=[
            PadDef("1", "thru_hole", "rect", 0.0, j1_pitch / 2.0, j1_pad, j1_pad, "VBAT_IN", drill=j1_drill, layers="*.Cu *.Mask"),
            PadDef("2", "thru_hole", "circle", 0.0, -j1_pitch / 2.0, j1_pad, j1_pad, "GND", drill=j1_drill, layers="*.Cu *.Mask"),
        ],
        polarity_mark=(0.0, j1_pitch / 2.0 + j1_pad / 2.0 + 1.5, "+"),
        silk_label=f"J1 {connector}",
    ))

    # 3. TVS D1 & Bulk Capacitors C1 (+ C2 if >=75A) — ALL straddling y=0!
    #    Pin 1 (VBAT_IN) sits strictly inside upper VBAT_IN pour (y > +1.5)!
    #    Pin 2 (GND) sits strictly inside lower GND pour (y < -1.5)!
    d1_x = j1_x + (10.5 if connector == "XT90" else 9.2)
    comps.append(Component(
        ref="D1", value=tvs_val, package="DO-214AA_SMB",
        kicad_fp="Diode_SMD:D_SMB", category="Protection",
        mpn=tvs_mpn, manufacturer="Littelfuse / Vishay",
        tr_supplier_1="Ozdisan", tr_supplier_2="Direnc.net",
        est_usd=0.35, est_try=14.0,
        notes=f"600W TVS surge clamp ({cells}S)",
        x=d1_x, y=0.0, body_w=4.6, body_h=7.2,
        pads=make_sm_2pin_pads(5.2, 2.2, 2.4, "VBAT_IN", "GND", vertical=True),
        polarity_mark=(0.0, 4.3, "K"), silk_label="D1",
    ))

    c1_x = d1_x + 8.6
    comps.append(Component(
        ref="C1", value=f"1000uF_{cap_v}V_LowESR", package="CP_Radial_D10.0mm_P5.00mm",
        kicad_fp="Capacitor_THT:CP_Radial_D10.0mm_P5.00mm", category="Capacitor",
        mpn=cap_mpn, manufacturer="Panasonic / Rubycon",
        tr_supplier_1="Ozdisan", tr_supplier_2="Direnc.net",
        est_usd=0.65, est_try=25.0,
        notes=f"Low-ESR bulk ripple filter, {cap_v}V",
        x=c1_x, y=0.0, body_w=10.2, body_h=10.2,
        pads=[
            PadDef("1", "thru_hole", "rect", 0.0, 2.8, 2.2, 2.2, "VBAT_IN", drill=1.0, layers="*.Cu *.Mask"),
            PadDef("2", "thru_hole", "circle", 0.0, -2.8, 2.2, 2.2, "GND", drill=1.0, layers="*.Cu *.Mask"),
        ],
        polarity_mark=(-3.4, 3.4, "+"), silk_label="C1",
    ))

    last_in_x = c1_x
    if extra_bulk:
        c2_x = c1_x + 10.2
        comps.append(Component(
            ref="C2", value=f"470uF_{cap_v}V_LowESR", package="CP_Radial_D8.0mm_P3.50mm",
            kicad_fp="Capacitor_THT:CP_Radial_D8.0mm_P3.50mm", category="Capacitor",
            mpn="EEU-FR1V471" if cap_v == 35 else "EEU-FR1H471", manufacturer="Panasonic / Rubycon",
            tr_supplier_1="Ozdisan", tr_supplier_2="Direnc.net",
            est_usd=0.50, est_try=19.0,
            notes="Secondary bulk cap for >=75A peak",
            x=c2_x, y=0.0, body_w=8.2, body_h=8.2,
            pads=[
                PadDef("1", "thru_hole", "rect", 0.0, 2.5, 2.0, 2.0, "VBAT_IN", drill=0.9, layers="*.Cu *.Mask"),
                PadDef("2", "thru_hole", "circle", 0.0, -2.5, 2.0, 2.0, "GND", drill=0.9, layers="*.Cu *.Mask"),
            ],
            polarity_mark=(-2.8, 2.8, "+"), silk_label="C2",
        ))
        last_in_x = c2_x

    # 4. Shunt Resistor Bank (R1, or R1A/R1B/R1C...) bridging VBAT_IN -> VBAT across upper split!
    shunt_x = last_in_x + 9.2
    sh_step = 4.6
    sh_y_top = 3.8 + (sh_n - 1) * sh_step
    # Ensure entire shunt bank clears H1 (-hx, +hy) including >=1.2 mm pad/track keepout!
    for cand_sx in [shunt_x, -hx - 7.8, -hx + 7.8, last_in_x + 13.5]:
        if cand_sx > last_in_x + 7.2 and avoids_holes(cand_sx, (3.8 + sh_y_top) / 2.0, 7.6, sh_y_top - 3.8 + 4.4, pad=0.6):
            shunt_x = cand_sx
            break
    sh_y_base = 3.8 + (sh_n - 1) * sh_step / 2.0
    for idx in range(sh_n):
        sy_pos = 3.8 + idx * sh_step
        ref = "R1" if sh_n == 1 else f"R1{chr(65 + idx)}"
        comps.append(Component(
            ref=ref, value=f"{ipc.shunt.unit_mohm:.1f}mOhm_3W", package="R_2512_6332Metric",
            kicad_fp="Resistor_SMD:R_2512_6332Metric", category="Shunt",
            mpn=ipc.shunt.mpn, manufacturer="Vishay Dale",
            tr_supplier_1="Ozdisan", tr_supplier_2="Direnc.net",
            est_usd=0.90, est_try=34.0,
            notes=f"Current sense shunt ({sh_n}x parallel = {ipc.shunt.eff_mohm:.3f} mOhm, {ipc.shunt.peak_mv:.1f}mV @{ipc.peak_current_a:.0f}A)",
            x=shunt_x, y=sy_pos, body_w=6.8, body_h=3.6,
            pads=make_sm_2pin_pads(5.2, 2.1, 3.3, "VBAT_IN", "VBAT", vertical=False),
            silk_label=ref,
        ))

    # HF decoupling MLCCs C3, C4 straddling y=0 right after shunts (Pin 1=VBAT, Pin 2=GND)!
    dec_x = shunt_x + 6.8
    comps.append(Component(
        ref="C3", value="10uF_50V_X7R", package="C_1206_3216Metric",
        kicad_fp="Capacitor_SMD:C_1206_3216Metric", category="Capacitor",
        mpn="CL31B106KBHNNNE", manufacturer="Samsung Electro-Mechanics",
        tr_supplier_1="Ozdisan", tr_supplier_2="Direnc.net",
        est_usd=0.15, est_try=6.0, notes="VBAT HF decoupling",
        x=dec_x, y=0.0, body_w=2.4, body_h=4.6,
        pads=make_sm_2pin_pads(4.2, 1.8, 1.2, "VBAT", "GND", vertical=True), silk_label="C3",
    ))
    comps.append(Component(
        ref="C4", value="100nF_50V_X7R", package="C_0603_1608Metric",
        kicad_fp="Capacitor_SMD:C_0603_1608Metric", category="Capacitor",
        mpn="CL10B104KB8NNNC", manufacturer="Samsung Electro-Mechanics",
        tr_supplier_1="Ozdisan", tr_supplier_2="Direnc.net",
        est_usd=0.02, est_try=1.0, notes="VBAT ceramic bypass",
        x=dec_x + 3.2, y=0.0, body_w=1.5, body_h=3.8,
        pads=make_sm_2pin_pads(3.8, 1.0, 0.9, "VBAT", "GND", vertical=True), silk_label="C4",
    ))

    # 5. ZERO-CROSSING ESC High-Current Distribution Pads (J2_1..J2_n)
    #    Arranged side-by-side horizontally along the right power corridor!
    #    EVERY "+" pad sits squarely INSIDE VBAT zone (y = +esc_dy > +1.5)!
    #    EVERY "-" pad sits squarely INSIDE GND zone  (y = -esc_dy < -1.5)!
    #    ZERO crossing stubs, ZERO foreign zone intersections!
    esc_dy = max(6.2, min(actual_zone_h * 0.52, 10.5))
    esc_start_x = hw - 4.2 - ipc.esc_pad_w_mm / 2.0
    esc_pad_h_eff = min(ipc.esc_pad_h_mm, max(5.2, actual_zone_h - 3.5))
    prev_ex: float | None = None
    for i in range(n_motors):
        ex = esc_start_x - i * esc_col_pitch if prev_ex is None else prev_ex - esc_col_pitch
        # Step cleanly left past any M3 hole keepout while preserving >= esc_col_pitch between columns
        for _ in range(3):
            moved = False
            for mx, my in hole_coords:
                if (abs(ex - mx) < (ipc.esc_pad_w_mm / 2.0 + 3.4)
                        and abs(esc_dy - abs(my)) < (esc_pad_h_eff / 2.0 + 3.4)):
                    ex = mx - (ipc.esc_pad_w_mm / 2.0 + 3.6)
                    moved = True
            if not moved:
                break
        prev_ex = ex
        comps.append(Component(
            ref=f"J2_{i+1}", value=f"ESC{i+1}_PWR", package=f"SolderPad_{ipc.esc_pad_w_mm:.1f}x{esc_pad_h_eff:.1f}",
            kicad_fp="Connector_Wire:SolderWirePad_1x02_SMD", category="Connector",
            mpn="SOLDER_PAD_2OZ", manufacturer="PCB",
            tr_supplier_1="PCB Fab", tr_supplier_2="Robocombo (silicone wire)",
            est_usd=0.0, est_try=0.0,
            notes=f"ESC{i+1} +/- power pads ({ipc.esc_wire_awg} AWG), zero-crossing direct busbar",
            x=ex, y=0.0, body_w=ipc.esc_pad_w_mm + 0.8, body_h=esc_dy * 2.0 + esc_pad_h_eff + 0.8,
            pads=[
                PadDef("1", "smd", "roundrect", 0.0, esc_dy, ipc.esc_pad_w_mm, esc_pad_h_eff, "VBAT"),
                PadDef("2", "smd", "roundrect", 0.0, -esc_dy, ipc.esc_pad_w_mm, esc_pad_h_eff, "GND"),
            ],
            bom_include=False, cpl_include=False,
            polarity_mark=(0.0, esc_dy + esc_pad_h_eff / 2.0 + 1.2, "+"),
            silk_label=f"E{i+1}" if n_motors > 4 else f"ESC{i+1}",
        ))

    # 6. Top Avionics Band: U2 (5V 3A Buck) + U3 (9V 2A VTX Buck) + D4 VBAT LED
    #    Generously spaced so NO silkscreen labels collide!
    def add_buck_block(idx: int, cx: float, cy: float, out_net: str, out_val: str,
                       ind_val: str, ind_mpn: str, rfb_bot: str, led_r: str, led_color: str,
                       led_mpn: str, mpn_ic: str, rating_txt: str) -> None:
        uref = f"U{idx}"
        lref = f"L{idx - 1}"
        b = 5 if idx == 2 else 9
        cin_ref, cboot_ref = f"C{b}", f"C{b+1}"
        cout1_ref, cout2_ref = f"C{b+2}", f"C{b+3}"
        rfb1_ref = f"R_FB{1 if idx == 2 else 3}"
        rfb2_ref = f"R_FB{2 if idx == 2 else 4}"
        ren_ref = f"R_EN{idx - 1}"
        d_ref = f"D{idx}"
        rled_ref = f"R_LED{idx - 1}"
        net_sw, net_boot, net_fb, net_en, net_led = (
            f"SW_{out_val}", f"BOOT_{out_val}", f"FB_{out_val}", f"EN_{out_val}", f"LED_{out_val}"
        )

        # Spread X positions cleanly (block spans cx-11 .. cx+21 = ~32 mm, plenty of room!)
        comps.append(Component(
            ref=cin_ref, value="22uF_50V_X7R", package="C_1210_3225Metric",
            kicad_fp="Capacitor_SMD:C_1210_3225Metric", category="Capacitor",
            mpn="CL32B226KBUYNNE", manufacturer="Samsung Electro-Mechanics",
            tr_supplier_1="Ozdisan", tr_supplier_2="Direnc.net",
            est_usd=0.28, est_try=11.0, notes=f"{out_val} buck input cap",
            x=cx - 9.0, y=cy - 1.5, body_w=3.6, body_h=2.8,
            pads=make_sm_2pin_pads(2.8, 1.15, 2.5, "VBAT", "GND", vertical=True), silk_label=cin_ref,
        ))
        comps.append(Component(
            ref=ren_ref, value="100k", package="R_0603_1608Metric",
            kicad_fp="Resistor_SMD:R_0603_1608Metric", category="Resistor",
            mpn="RC0603FR-07100KL", manufacturer="Yageo",
            tr_supplier_1="Ozdisan", tr_supplier_2="Direnc.net",
            est_usd=0.01, est_try=0.5, notes=f"{uref} EN pull-up",
            x=cx - 9.0, y=cy + 3.2, body_w=2.0, body_h=1.2,
            pads=make_sm_2pin_pads(1.5, 0.8, 0.95, "VBAT", net_en), silk_label=ren_ref,
        ))
        comps.append(Component(
            ref=uref, value=f"{out_val}_{rating_txt}_Buck", package="SOIC-8-1EP_3.9x4.9mm_P1.27mm",
            kicad_fp="Package_SO:SOIC-8-1EP_3.9x4.9mm_P1.27mm_EP2.29x3mm", category="Power IC",
            mpn=mpn_ic, manufacturer="Texas Instruments",
            tr_supplier_1="Ozdisan", tr_supplier_2="Direnc.net (MP1584/LM2596 alt.)",
            est_usd=2.65 if idx == 2 else 2.25, est_try=100.0 if idx == 2 else 85.0,
            notes=f"3.8-36V sync buck {out_val} {rating_txt} (3S-8S safe)",
            x=cx - 1.5, y=cy - 0.5, body_w=5.2, body_h=6.8,
            pads=make_soic8_ep_pads(["GND", "VBAT", net_en, "", net_fb, "GND", net_boot, net_sw]),
            polarity_mark=(-2.5, -3.5, "1"), silk_label=uref,
        ))
        comps.append(Component(
            ref=cboot_ref, value="100nF_50V", package="C_0603_1608Metric",
            kicad_fp="Capacitor_SMD:C_0603_1608Metric", category="Capacitor",
            mpn="CL10B104KB8NNNC", manufacturer="Samsung Electro-Mechanics",
            tr_supplier_1="Ozdisan", tr_supplier_2="Direnc.net",
            est_usd=0.02, est_try=1.0, notes=f"{uref} bootstrap cap",
            x=cx + 4.8, y=cy + 3.6, body_w=2.0, body_h=1.2,
            pads=make_sm_2pin_pads(1.5, 0.8, 0.95, net_boot, net_sw), silk_label=cboot_ref,
        ))
        comps.append(Component(
            ref=lref, value=ind_val, package="L_Bourns_SRP5030T",
            kicad_fp="Inductor_SMD:L_Bourns_SRP5030T", category="Inductor",
            mpn=ind_mpn, manufacturer="Bourns",
            tr_supplier_1="Ozdisan", tr_supplier_2="Direnc.net",
            est_usd=0.62, est_try=24.0, notes=f"{out_val} shielded power inductor",
            x=cx + 6.5, y=cy - 1.5, body_w=6.0, body_h=5.2,
            pads=make_sm_2pin_pads(4.5, 1.8, 3.0, net_sw, out_net), silk_label=lref,
        ))
        comps.append(Component(
            ref=rfb1_ref, value="100k_1%", package="R_0603_1608Metric",
            kicad_fp="Resistor_SMD:R_0603_1608Metric", category="Resistor",
            mpn="RC0603FR-07100KL", manufacturer="Yageo",
            tr_supplier_1="Ozdisan", tr_supplier_2="Direnc.net",
            est_usd=0.01, est_try=0.5, notes=f"{out_val} FB top resistor",
            x=cx + 11.4, y=cy + 3.6, body_w=2.0, body_h=1.2,
            pads=make_sm_2pin_pads(1.5, 0.8, 0.95, out_net, net_fb), silk_label=f"FB{1 if idx==2 else 3}",
        ))
        comps.append(Component(
            ref=rfb2_ref, value=rfb_bot, package="R_0603_1608Metric",
            kicad_fp="Resistor_SMD:R_0603_1608Metric", category="Resistor",
            mpn=yageo_mpn(rfb_bot, "F"),
            manufacturer="Yageo", tr_supplier_1="Ozdisan", tr_supplier_2="Direnc.net",
            est_usd=0.01, est_try=0.5, notes=f"{out_val} FB bottom resistor",
            x=cx + 16.5, y=cy + 3.6, body_w=2.0, body_h=1.2,
            pads=make_sm_2pin_pads(1.5, 0.8, 0.95, net_fb, "GND"), silk_label=f"FB{2 if idx==2 else 4}",
        ))
        comps.append(Component(
            ref=cout1_ref, value="22uF_16V_X7R", package="C_1206_3216Metric",
            kicad_fp="Capacitor_SMD:C_1206_3216Metric", category="Capacitor",
            mpn="CL31B226KAHNNNE", manufacturer="Samsung Electro-Mechanics",
            tr_supplier_1="Ozdisan", tr_supplier_2="Direnc.net",
            est_usd=0.18, est_try=7.0, notes=f"{out_val} output filter 1",
            x=cx + 13.6, y=cy - 3.0, body_w=3.6, body_h=2.0,
            pads=make_sm_2pin_pads(2.9, 1.15, 1.8, out_net, "GND"), silk_label=cout1_ref,
        ))
        comps.append(Component(
            ref=cout2_ref, value="22uF_16V_X7R", package="C_1206_3216Metric",
            kicad_fp="Capacitor_SMD:C_1206_3216Metric", category="Capacitor",
            mpn="CL31B226KAHNNNE", manufacturer="Samsung Electro-Mechanics",
            tr_supplier_1="Ozdisan", tr_supplier_2="Direnc.net",
            est_usd=0.18, est_try=7.0, notes=f"{out_val} output filter 2",
            x=cx + 13.6, y=cy + 0.2, body_w=3.6, body_h=2.0,
            pads=make_sm_2pin_pads(2.9, 1.15, 1.8, out_net, "GND"), silk_label=cout2_ref,
        ))
        comps.append(Component(
            ref=rled_ref, value=led_r, package="R_0603_1608Metric",
            kicad_fp="Resistor_SMD:R_0603_1608Metric", category="Resistor",
            mpn=yageo_mpn(led_r, "J"), manufacturer="Yageo",
            tr_supplier_1="Ozdisan", tr_supplier_2="Direnc.net",
            est_usd=0.01, est_try=0.5, notes=f"{out_val} LED limit",
            x=cx + 19.6, y=cy - 3.0, body_w=2.0, body_h=1.2,
            pads=make_sm_2pin_pads(1.5, 0.8, 0.95, out_net, net_led), silk_label=f"RL{idx-1}",
        ))
        comps.append(Component(
            ref=d_ref, value=f"LED_{led_color}", package="LED_0603_1608Metric",
            kicad_fp="LED_SMD:LED_0603_1608Metric", category="LED",
            mpn=led_mpn, manufacturer="Lite-On / Everlight",
            tr_supplier_1="Ozdisan", tr_supplier_2="Direnc.net",
            est_usd=0.04, est_try=1.5, notes=f"{out_val} power OK indicator",
            x=cx + 19.6, y=cy + 0.2, body_w=2.0, body_h=1.2,
            pads=make_sm_2pin_pads(1.5, 0.8, 0.95, net_led, "GND"),
            polarity_mark=(0.9, 0.0, "K"), silk_label=d_ref,
        ))

        # Real SOIC-8-EP pinout at (ucx=cx-1.5, ucy=cy-0.5):
        #   Bottom (y=ucy-2.55): 1=GND(-1.905), 2=VBAT(-0.635), 3=EN(+0.635), 4=PG(+1.905)
        #   Top    (y=ucy+2.55): 8=SW(-1.905),  7=BOOT(-0.635), 6=GND(+0.635), 5=FB(+1.905)
        ucx, ucy = cx - 1.5, cy - 0.5

        def add_ortho(net: str, lyr: str, pts: list[tuple[float, float]], w: float) -> None:
            for (x1, y1), (x2, y2) in zip(pts[:-1], pts[1:]):
                if abs(x1 - x2) > 0.01 or abs(y1 - y2) > 0.01:
                    tracks.append(TrackDef(net, lyr, x1, y1, x2, y2, w))

        # 1. SW (pin 8 top-left) -> UP above C_BOOT/R_FB -> RIGHT -> down via B.Cu to L1 pin 1!
        add_ortho(net_sw, "F.Cu", [(ucx - 1.905, ucy + 2.55), (ucx - 1.905, cy + 5.1), (cx + 4.25, cy + 5.1)], 0.45)
        vias.append(ViaDef(net_sw, round(cx + 4.25, 3), round(cy + 5.1, 3), drill=0.3, size=0.6))
        add_ortho(net_sw, "B.Cu", [(cx + 4.25, cy + 5.1), (cx + 4.25, cy - 1.5)], 0.45)
        vias.append(ViaDef(net_sw, round(cx + 4.25, 3), round(cy - 1.5, 3), drill=0.3, size=0.6))
        # 2. BOOT (pin 7 top-mid-left) -> straight UP to cy+3.6 (0.77mm clear of U2.5/6!) -> RIGHT to C_BOOT.1!
        add_ortho(net_boot, "F.Cu", [(ucx - 0.635, ucy + 2.55), (ucx - 0.635, cy + 3.6), (cx + 4.05, cy + 3.6)], 0.22)
        add_ortho(net_sw, "F.Cu", [(cx + 5.55, cy + 3.6), (cx + 5.55, cy + 5.1), (cx + 4.25, cy + 5.1)], 0.22)
        # 3. FB (pin 5 top-right) -> straight UP to cy+2.1 -> RIGHT -> R_FB1.2 -> R_FB2.1
        add_ortho(net_fb, "F.Cu", [(ucx + 1.905, ucy + 2.55), (ucx + 1.905, cy + 2.1), (cx + 12.15, cy + 2.1), (cx + 12.15, cy + 3.6), (cx + 15.75, cy + 3.6)], 0.22)
        # 4. OUT rail (L1.2 -> C_OUT1.1 & C_OUT2.1 -> R_FB1.1 via B.Cu hop -> R_LED.1)
        add_ortho(out_net, "F.Cu", [(cx + 8.75, cy - 1.5), (cx + 12.15, cy - 1.5), (cx + 12.15, cy - 3.0)], 0.55)
        tracks.append(TrackDef(out_net, "F.Cu", cx + 12.15, cy - 3.0, cx + 12.15, cy + 0.2, 0.55))
        vias.append(ViaDef(out_net, round(cx + 10.65, 3), round(cy + 0.2, 3), drill=0.3, size=0.6))
        vias.append(ViaDef(out_net, round(cx + 10.65, 3), round(cy + 3.6, 3), drill=0.3, size=0.6))
        tracks.append(TrackDef(out_net, "F.Cu", cx + 12.15, cy + 0.2, cx + 10.65, cy + 0.2, 0.25))
        tracks.append(TrackDef(out_net, "B.Cu", cx + 10.65, cy + 0.2, cx + 10.65, cy + 3.6, 0.25))
        add_ortho(out_net, "F.Cu", [(cx + 12.15, cy - 3.0), (cx + 12.15, cy - 4.4), (cx + 18.85, cy - 4.4), (cx + 18.85, cy - 3.0)], 0.30)
        # 5. EN (pin 3 bottom-right) -> DOWN via B.Cu to R_EN.2
        add_ortho(net_en, "F.Cu", [(ucx + 0.635, ucy - 2.55), (ucx + 0.635, cy - 4.2)], 0.20)
        vias.append(ViaDef(net_en, round(ucx + 0.635, 3), round(cy - 4.2, 3), drill=0.3, size=0.6))
        add_ortho(net_en, "B.Cu", [(ucx + 0.635, cy - 4.2), (cx - 8.25, cy - 4.2), (cx - 8.25, cy + 3.2)], 0.20)
        vias.append(ViaDef(net_en, round(cx - 8.25, 3), round(cy + 3.2, 3), drill=0.3, size=0.6))
        # 6. VIN (pin 2 bottom-mid-left) -> DOWN to cy-4.9 (clear of C_IN.2!) -> LEFT -> UP to C_IN.1 & R_EN.1
        add_ortho("VBAT", "F.Cu", [(ucx - 0.635, ucy - 2.55), (ucx - 0.635, cy - 4.9), (cx - 11.4, cy - 4.9), (cx - 11.4, cy - 0.1), (cx - 9.0, cy - 0.1)], 0.38)
        add_ortho("VBAT", "F.Cu", [(cx - 11.4, cy - 0.1), (cx - 11.4, cy + 3.2), (cx - 9.75, cy + 3.2)], 0.28)
        # 7. LED (R_LED.2 -> D_LED.1 cleanly)
        add_ortho(net_led, "F.Cu", [(cx + 20.35, cy - 3.0), (cx + 20.35, cy - 1.3), (cx + 18.85, cy - 1.3), (cx + 18.85, cy + 0.2)], 0.22)
        # 8. Local GND ties: Pin 1 left escape, Pin 6 straight into Exposed Pad (0,0) per TI datasheet!
        add_ortho("GND", "F.Cu", [(ucx - 1.905, ucy - 2.55), (ucx - 3.4, ucy - 2.55)], 0.28)
        vias.append(ViaDef("GND", round(ucx - 3.4, 3), round(ucy - 2.55, 3), drill=0.3, size=0.6))
        tracks.append(TrackDef("GND", "F.Cu", ucx + 0.635, ucy + 2.55, ucx + 0.635, ucy, 0.28))
        vias.append(ViaDef("GND", round(ucx, 3), round(ucy, 3), drill=0.3, size=0.6))
        for gx, gy in [(cx - 9.0, cy - 2.9), (cx + 15.05, cy - 3.0), (cx + 15.05, cy + 0.2), (cx + 17.25, cy + 3.6), (cx + 20.35, cy + 0.2)]:
            vias.append(ViaDef("GND", round(gx, 3), round(gy, 3), drill=0.3, size=0.6))

    buck_left_x = -hw + 16.5
    buck_right_x = hw - 28.0
    add_buck_block(
        2, buck_left_x, top_y, "+5V", "5V", "10uH_4.5A", "SRP5030T-100M",
        "24.9k_1%", "1k", "GRN", "LTST-C191KGKT", "LMR33630ADDAR", "3A"
    )
    add_buck_block(
        3, buck_right_x, top_y, "+9V", "9V", "15uH_3.5A", "SRP5030T-150M",
        "12.4k_1%", "2.2k", "AMB", "LTST-C191KSKT", "LMR33620ADDAR", "2A"
    )

    # VBAT indicator LED centered cleanly between the two buck blocks
    mid_top_x = (buck_left_x + 21.0 + buck_right_x - 10.5) / 2.0
    comps.append(Component(
        ref="R_LED3", value=vbat_led_r, package="R_0603_1608Metric",
        kicad_fp="Resistor_SMD:R_0603_1608Metric", category="Resistor",
        mpn=yageo_mpn(vbat_led_r, "J"), manufacturer="Yageo",
        tr_supplier_1="Ozdisan", tr_supplier_2="Direnc.net",
        est_usd=0.01, est_try=0.5, notes=f"VBAT LED limit ({cells}S)",
        x=mid_top_x, y=top_y - 2.2, body_w=2.0, body_h=1.2,
        pads=make_sm_2pin_pads(1.5, 0.8, 0.95, "VBAT", "LED_VBAT"), silk_label="RL3",
    ))
    comps.append(Component(
        ref="D4", value="LED_RED", package="LED_0603_1608Metric",
        kicad_fp="LED_SMD:LED_0603_1608Metric", category="LED",
        mpn="LTST-C191KRKT", manufacturer="Lite-On / Everlight",
        tr_supplier_1="Ozdisan", tr_supplier_2="Direnc.net",
        est_usd=0.04, est_try=1.5, notes="VBAT present LED",
        x=mid_top_x, y=top_y + 1.2, body_w=2.0, body_h=1.2,
        pads=make_sm_2pin_pads(1.5, 0.8, 0.95, "LED_VBAT", "GND"),
        polarity_mark=(0.9, 0.0, "K"), silk_label="D4",
    ))
    tracks.append(TrackDef("LED_VBAT", "F.Cu", mid_top_x + 0.75, top_y - 2.2, mid_top_x + 0.75, top_y - 0.5, 0.25))
    tracks.append(TrackDef("LED_VBAT", "F.Cu", mid_top_x + 0.75, top_y - 0.5, mid_top_x - 0.75, top_y - 0.5, 0.25))
    tracks.append(TrackDef("LED_VBAT", "F.Cu", mid_top_x - 0.75, top_y - 0.5, mid_top_x - 0.75, top_y + 1.2, 0.25))
    vias.append(ViaDef("GND", round(mid_top_x + 1.9, 3), round(top_y + 1.2, 3), drill=0.3, size=0.6))
    tracks.append(TrackDef("GND", "F.Cu", mid_top_x + 0.75, top_y + 1.2, mid_top_x + 1.9, top_y + 1.2, 0.25))

    # 7. Bottom Avionics Band: U4 3.3V LDO, U1 INA226 + Kelvin filters + pullups, J3 FC, J5 VTX, J4 PWM
    # U4 3.3V LDO
    u4_x = -hw + 12.0
    comps.append(Component(
        ref="U4", value="AP2112K-3.3", package="SOT-23-5",
        kicad_fp="Package_TO_SOT_SMD:SOT-23-5", category="Power IC",
        mpn="AP2112K-3.3TRG1", manufacturer="Diodes Inc.",
        tr_supplier_1="Ozdisan", tr_supplier_2="Direnc.net",
        est_usd=0.18, est_try=7.0, notes="3.3V 600mA LDO for INA226 & I2C pull-ups",
        x=u4_x, y=bot_y, body_w=3.2, body_h=3.2,
        pads=make_sot23_5_pads(["+5V", "GND", "+5V", "", "+3V3"]),
        polarity_mark=(-1.6, 1.3, "1"), silk_label="U4",
    ))
    comps.append(Component(
        ref="C13", value="1uF_16V", package="C_0603_1608Metric",
        kicad_fp="Capacitor_SMD:C_0603_1608Metric", category="Capacitor",
        mpn="CL10B105KO8NNNC", manufacturer="Samsung Electro-Mechanics",
        tr_supplier_1="Ozdisan", tr_supplier_2="Direnc.net",
        est_usd=0.02, est_try=1.0, notes="U4 LDO input cap",
        x=u4_x - 4.4, y=bot_y, body_w=2.0, body_h=1.2,
        pads=make_sm_2pin_pads(1.5, 0.8, 0.95, "+5V", "GND"), silk_label="C13",
    ))
    comps.append(Component(
        ref="C14", value="1uF_16V", package="C_0603_1608Metric",
        kicad_fp="Capacitor_SMD:C_0603_1608Metric", category="Capacitor",
        mpn="CL10B105KO8NNNC", manufacturer="Samsung Electro-Mechanics",
        tr_supplier_1="Ozdisan", tr_supplier_2="Direnc.net",
        est_usd=0.02, est_try=1.0, notes="U4 LDO output cap",
        x=u4_x + 4.4, y=bot_y, body_w=2.0, body_h=1.2,
        pads=make_sm_2pin_pads(1.5, 0.8, 0.95, "+3V3", "GND"), silk_label="C14",
    ))

    # U1 INA226 Current/Voltage Sensor + Kelvin R_S1/R_S2 + R_PU1/R_PU2 + C_U1
    u1_x = u4_x + 17.0
    comps.append(Component(
        ref="U1", value="INA226", package="VSSOP-10_3.0x3.0mm_P0.5mm",
        kicad_fp="Package_SO:VSSOP-10_3.0x3.0mm_P0.5mm", category="Sensor IC",
        mpn="INA226AIDGSR", manufacturer="Texas Instruments",
        tr_supplier_1="Ozdisan", tr_supplier_2="Direnc.net",
        est_usd=1.95, est_try=75.0, notes="16-bit I2C current/voltage monitor (addr 0x40)",
        x=u1_x, y=bot_y, body_w=5.8, body_h=3.6,
        pads=make_msop10_pads(["GND", "GND", "INA_ALERT", "I2C_SDA", "I2C_SCL", "+3V3", "GND", "VBAT", "SHUNT_N", "SHUNT_P"]),
        polarity_mark=(-2.8, 1.5, "1"), silk_label="U1",
    ))
    comps.append(Component(
        ref="C_U1", value="100nF_16V", package="C_0603_1608Metric",
        kicad_fp="Capacitor_SMD:C_0603_1608Metric", category="Capacitor",
        mpn="CL10B104KB8NNNC", manufacturer="Samsung Electro-Mechanics",
        tr_supplier_1="Ozdisan", tr_supplier_2="Direnc.net",
        est_usd=0.02, est_try=1.0, notes="INA226 VDD decoupling",
        x=u1_x + 1.5, y=bot_y - 3.6, body_w=2.0, body_h=1.2,
        pads=make_sm_2pin_pads(1.5, 0.8, 0.95, "+3V3", "GND"), silk_label="CU1",
    ))
    comps.append(Component(
        ref="R_S1", value="10R_1%", package="R_0603_1608Metric",
        kicad_fp="Resistor_SMD:R_0603_1608Metric", category="Resistor",
        mpn="RC0603FR-0710RL", manufacturer="Yageo",
        tr_supplier_1="Ozdisan", tr_supplier_2="Direnc.net",
        est_usd=0.01, est_try=0.5, notes="Kelvin filter IN+",
        x=u1_x + 6.4, y=bot_y + 2.4, body_w=2.0, body_h=1.2,
        pads=make_sm_2pin_pads(1.5, 0.8, 0.95, "SHUNT_P", "VBAT_IN"), silk_label="RS1",
    ))
    comps.append(Component(
        ref="R_S2", value="10R_1%", package="R_0603_1608Metric",
        kicad_fp="Resistor_SMD:R_0603_1608Metric", category="Resistor",
        mpn="RC0603FR-0710RL", manufacturer="Yageo",
        tr_supplier_1="Ozdisan", tr_supplier_2="Direnc.net",
        est_usd=0.01, est_try=0.5, notes="Kelvin filter IN-",
        x=u1_x + 6.4, y=bot_y - 1.6, body_w=2.0, body_h=1.2,
        pads=make_sm_2pin_pads(1.5, 0.8, 0.95, "SHUNT_N", "VBAT"), silk_label="RS2",
    ))
    comps.append(Component(
        ref="R_PU1", value="4.7k", package="R_0603_1608Metric",
        kicad_fp="Resistor_SMD:R_0603_1608Metric", category="Resistor",
        mpn="RC0603JR-074K7L", manufacturer="Yageo",
        tr_supplier_1="Ozdisan", tr_supplier_2="Direnc.net",
        est_usd=0.01, est_try=0.5, notes="I2C SDA pull-up to 3.3V",
        x=u1_x - 5.6, y=bot_y + 2.4, body_w=2.0, body_h=1.2,
        pads=make_sm_2pin_pads(1.5, 0.8, 0.95, "+3V3", "I2C_SDA"), silk_label="PU1",
    ))
    comps.append(Component(
        ref="R_PU2", value="4.7k", package="R_0603_1608Metric",
        kicad_fp="Resistor_SMD:R_0603_1608Metric", category="Resistor",
        mpn="RC0603JR-074K7L", manufacturer="Yageo",
        tr_supplier_1="Ozdisan", tr_supplier_2="Direnc.net",
        est_usd=0.01, est_try=0.5, notes="I2C SCL pull-up to 3.3V",
        x=u1_x - 5.6, y=bot_y - 3.6, body_w=2.0, body_h=1.2,
        pads=make_sm_2pin_pads(1.5, 0.8, 0.95, "+3V3", "I2C_SCL"), silk_label="PU2",
    ))

    # J3 FC Power + I2C Telemetry (JST-GH 6-pin 1.25mm pitch)
    j3_x = u1_x + 14.2
    comps.append(Component(
        ref="J3", value="FC_PWR_I2C_6P", package="JST_GH_SM06B-GHS-TB_1x06_P1.25mm",
        kicad_fp="Connector_JST:JST_GH_SM06B-GHS-TB_1x06-1MP_P1.25mm_Horizontal", category="Connector",
        mpn="SM06B-GHS-TB", manufacturer="JST",
        tr_supplier_1="Ozdisan", tr_supplier_2="Robocombo",
        est_usd=0.45, est_try=17.0, notes="FC power/I2C: +5V,+5V,SCL,SDA,GND,GND",
        x=j3_x, y=bot_y, body_w=9.8, body_h=5.2,
        pads=[
            PadDef("1", "smd", "roundrect", -3.125, -1.6, 0.65, 1.8, "+5V"),
            PadDef("2", "smd", "roundrect", -1.875, -1.6, 0.65, 1.8, "+5V"),
            PadDef("3", "smd", "roundrect", -0.625, -1.6, 0.65, 1.8, "I2C_SCL"),
            PadDef("4", "smd", "roundrect", 0.625, -1.6, 0.65, 1.8, "I2C_SDA"),
            PadDef("5", "smd", "roundrect", 1.875, -1.6, 0.65, 1.8, "GND"),
            PadDef("6", "smd", "roundrect", 3.125, -1.6, 0.65, 1.8, "GND"),
        ],
        polarity_mark=(-3.125, -3.1, "1"), silk_label="J3 FC/I2C",
    ))

    # J5 VTX / Camera 9V Power (JST-GH 4-pin 1.25mm pitch)
    j5_x = j3_x + 11.2
    comps.append(Component(
        ref="J5", value="VTX_9V_4P", package="JST_GH_SM04B-GHS-TB_1x04_P1.25mm",
        kicad_fp="Connector_JST:JST_GH_SM04B-GHS-TB_1x04-1MP_P1.25mm_Horizontal", category="Connector",
        mpn="SM04B-GHS-TB", manufacturer="JST",
        tr_supplier_1="Ozdisan", tr_supplier_2="Robocombo",
        est_usd=0.35, est_try=13.0, notes="VTX/FPV 9V output: +9V,+9V,GND,GND",
        x=j5_x, y=bot_y, body_w=7.2, body_h=5.2,
        pads=[
            PadDef("1", "smd", "roundrect", -1.875, -1.6, 0.65, 1.8, "+9V"),
            PadDef("2", "smd", "roundrect", -0.625, -1.6, 0.65, 1.8, "+9V"),
            PadDef("3", "smd", "roundrect", 0.625, -1.6, 0.65, 1.8, "GND"),
            PadDef("4", "smd", "roundrect", 1.875, -1.6, 0.65, 1.8, "GND"),
        ],
        polarity_mark=(-1.875, -3.1, "1"), silk_label="J5 VTX 9V",
    ))

    # J4 Servo / Motor PWM Distribution Header(s) (2.54mm 3-pin bank)
    pwm_nets: list[tuple[str, str]] = []
    for i in range(n_motors):
        pwm_nets.append((f"M{i+1}", f"PWM_M{i+1}"))
    for i in range(n_servos):
        pwm_nets.append((f"S{i+1}", f"PWM_S{i+1}"))
    n_pwm = len(pwm_nets)
    j4_w = max(8.0, n_pwm * 2.54 + 1.2)
    j4_x = min(hw - j4_w / 2.0 - 3.5, max(j5_x + 7.5 + j4_w / 2.0, hw - j4_w / 2.0 - 5.0))
    j4_pads: list[PadDef] = []
    for i, (_, sig_net) in enumerate(pwm_nets):
        ox = -(n_pwm - 1) * 2.54 / 2.0 + i * 2.54
        # 3-pin standard servo/ESC header: S (top), +5V (mid), GND (bot)
        j4_pads.append(PadDef(f"{i*3+1}", "thru_hole", "rect" if i == 0 else "circle",
                              ox, 2.54, 1.65, 1.65, sig_net, drill=0.95, layers="*.Cu *.Mask"))
        j4_pads.append(PadDef(f"{i*3+2}", "thru_hole", "circle",
                              ox, 0.0, 1.65, 1.65, "+5V", drill=0.95, layers="*.Cu *.Mask"))
        j4_pads.append(PadDef(f"{i*3+3}", "thru_hole", "circle",
                              ox, -2.54, 1.65, 1.65, "GND", drill=0.95, layers="*.Cu *.Mask"))
    comps.append(Component(
        ref="J4", value=f"PWM_{n_motors}M_{n_servos}S", package=f"PinHeader_3x{n_pwm:02d}_P2.54mm",
        kicad_fp=f"Connector_PinHeader_2.54mm:PinHeader_2x{n_pwm:02d}_P2.54mm_Vertical", category="Connector",
        mpn=f"PH254-3X{n_pwm}", manufacturer="Generic / Samtec",
        tr_supplier_1="Direnc.net", tr_supplier_2="Robotistan",
        est_usd=0.30, est_try=12.0, notes=f"PWM rail: {n_motors} motor + {n_servos} servo (S/+5V/GND)",
        x=j4_x, y=bot_y, body_w=j4_w, body_h=7.8,
        pads=j4_pads, polarity_mark=(-j4_w / 2.0 + 1.4, 3.6, "S"), silk_label=f"J4 PWM({n_pwm}ch)",
    ))

    if use_servo_cap:
        c_srv_x = max(j5_x + 5.2, j4_x - j4_w / 2.0 - 3.0)
        if c_srv_x - 2.0 > j5_x + 3.6:
            comps.append(Component(
                ref="C_SRV", value="47uF_16V", package="C_1210_3225Metric",
                kicad_fp="Capacitor_SMD:C_1210_3225Metric", category="Capacitor",
                mpn="CL32A476KOJNNNE", manufacturer="Samsung Electro-Mechanics",
                tr_supplier_1="Ozdisan", tr_supplier_2="Direnc.net",
                est_usd=0.22, est_try=8.5, notes="Local servo rail decoupling cap",
                x=c_srv_x, y=bot_y, body_w=3.6, body_h=2.8,
                pads=make_sm_2pin_pads(2.8, 1.15, 2.5, "+5V", "GND", vertical=True), silk_label="CSRV",
            ))

    # Clean non-crossing Kelvin + I2C + LDO + outer-margin +5V/+9V/VBAT tracks (with layer vias!)
    def ortho(net: str, lyr: str, pts: list[tuple[float, float]], width: float) -> None:
        for (x1, y1), (x2, y2) in zip(pts[:-1], pts[1:]):
            if abs(x1 - x2) > 0.01 or abs(y1 - y2) > 0.01:
                tracks.append(TrackDef(net, lyr, x1, y1, x2, y2, width))

    # Kelvin SHUNT_P (U1.10 = +2.2, +1.0 -> R_S1.1 = +5.65, +2.4) & SHUNT_N (U1.9 = +2.2, +0.5 -> R_S2.1 = +5.65, -1.6)
    ortho("SHUNT_P", "F.Cu", [(u1_x + 2.2, bot_y + 1.0), (u1_x + 4.3, bot_y + 1.0), (u1_x + 4.3, bot_y + 2.4), (u1_x + 5.65, bot_y + 2.4)], 0.22)
    ortho("SHUNT_N", "F.Cu", [(u1_x + 2.2, bot_y + 0.5), (u1_x + 3.7, bot_y + 0.5), (u1_x + 3.7, bot_y - 1.6), (u1_x + 5.65, bot_y - 1.6)], 0.22)
    # I2C SDA & SCL routed on B.Cu BELOW J3 — vias placed cleanly on PU1/PU2 vertical legs (>2.5 mm apart!)
    ortho("I2C_SDA", "F.Cu", [(u1_x - 2.2, bot_y - 0.5), (u1_x - 4.85, bot_y - 0.5), (u1_x - 4.85, bot_y + 2.4)], 0.22)
    vias.append(ViaDef("I2C_SDA", round(u1_x - 4.85, 3), round(bot_y + 1.0, 3), drill=0.3, size=0.6))
    ortho("I2C_SDA", "B.Cu", [(u1_x - 4.85, bot_y + 1.0), (u1_x - 4.85, bot_y - 6.3), (j3_x + 0.625, bot_y - 6.3), (j3_x + 0.625, bot_y - 1.6)], 0.22)
    vias.append(ViaDef("I2C_SDA", round(j3_x + 0.625, 3), round(bot_y - 1.6, 3), drill=0.3, size=0.6))
    ortho("I2C_SCL", "F.Cu", [(u1_x - 2.2, bot_y - 1.0), (u1_x - 4.85, bot_y - 1.0), (u1_x - 4.85, bot_y - 3.6)], 0.22)
    vias.append(ViaDef("I2C_SCL", round(u1_x - 3.9, 3), round(bot_y - 2.4, 3), drill=0.3, size=0.6))
    tracks.append(TrackDef("I2C_SCL", "F.Cu", u1_x - 3.9, bot_y - 1.0, u1_x - 3.9, bot_y - 2.4, 0.22))
    ortho("I2C_SCL", "B.Cu", [(u1_x - 3.9, bot_y - 2.4), (u1_x - 3.9, bot_y - 5.3), (j3_x - 0.625, bot_y - 5.3), (j3_x - 0.625, bot_y - 1.6)], 0.22)
    vias.append(ViaDef("I2C_SCL", round(j3_x - 0.625, 3), round(bot_y - 1.6, 3), drill=0.3, size=0.6))
    # +3V3 rail: U4.5 -> C14.1 -> R_PU1.1 -> U1.6 (+2.2, -1.0 via B.Cu so clear of SHUNT_P!)
    ortho("+3V3", "F.Cu", [(u4_x + 1.1, bot_y + 0.95), (u4_x + 3.65, bot_y + 0.95), (u4_x + 3.65, bot_y)], 0.28)
    ortho("+3V3", "F.Cu", [(u4_x + 3.65, bot_y + 0.95), (u4_x + 3.65, bot_y + 4.4), (u1_x - 6.35, bot_y + 4.4), (u1_x - 6.35, bot_y + 2.4)], 0.25)
    vias.append(ViaDef("+3V3", round(u1_x - 6.35, 3), round(bot_y + 4.4, 3), drill=0.3, size=0.6))
    ortho("+3V3", "B.Cu", [(u1_x - 6.35, bot_y + 4.4), (u1_x + 0.8, bot_y + 4.4), (u1_x + 0.8, bot_y - 1.0)], 0.25)
    vias.append(ViaDef("+3V3", round(u1_x + 0.8, 3), round(bot_y - 1.0, 3), drill=0.3, size=0.6))
    tracks.append(TrackDef("+3V3", "F.Cu", u1_x + 0.8, bot_y - 1.0, u1_x + 2.2, bot_y - 1.0, 0.22))
    # +5V routed cleanly along LEFT outer border margin on B.Cu (below EN_5V at top_y-3.9!)
    # +5V: drop to B.Cu AT top_y-4.4 (above VBAT!) -> down left margin -> across bottom on F.Cu at bot_y-4.9 (clear of I2C B.Cu & R_PU2/C_U1!)
    left_ch_x = -hw + 1.8
    vias.append(ViaDef("+5V", round(buck_left_x + 12.15, 3), round(top_y - 4.4, 3), drill=0.35, size=0.7))
    ortho("+5V", "B.Cu", [(buck_left_x + 12.15, top_y - 4.4), (buck_left_x + 12.15, top_y - 6.6), (left_ch_x, top_y - 6.6), (left_ch_x, bot_y - 6.3)], 0.50)
    vias.append(ViaDef("+5V", round(left_ch_x, 3), round(bot_y - 6.3, 3), drill=0.35, size=0.7))
    ortho("+5V", "F.Cu", [(left_ch_x, bot_y - 6.3), (left_ch_x, bot_y - 4.9), (j3_x - 2.5, bot_y - 4.9), (j3_x - 2.5, bot_y - 1.6)], 0.45)
    ortho("+5V", "F.Cu", [(j3_x - 3.125, bot_y - 1.6), (j3_x - 1.875, bot_y - 1.6)], 0.45)
    # J4 +5V enters horizontally from LEFT of J4 straight along middle +5V row (bot_y = 0) — zero GND pin hit!
    j4_left_x = j4_x - j4_w / 2.0 - 1.2
    j4_right_x = j4_x + j4_w / 2.0 + 1.0
    ortho("+5V", "F.Cu", [(j3_x - 2.5, bot_y - 1.6), (j3_x - 2.5, bot_y - 4.2), (j4_left_x, bot_y - 4.2), (j4_left_x, bot_y), (j4_x + (n_pwm - 1) * 1.27, bot_y)], 0.42)
    # +5V branch to U4.1/U4.3/C13.1 — straight off F.Cu left margin!
    ortho("+5V", "F.Cu", [(left_ch_x, bot_y - 4.9), (left_ch_x, bot_y), (u4_x - 5.15, bot_y)], 0.35)
    ortho("+5V", "F.Cu", [(u4_x - 5.15, bot_y), (u4_x - 5.15, bot_y + 2.2), (u4_x - 2.4, bot_y + 2.2), (u4_x - 2.4, bot_y + 0.95), (u4_x - 1.1, bot_y + 0.95)], 0.28)
    ortho("+5V", "F.Cu", [(u4_x - 2.4, bot_y + 0.95), (u4_x - 2.4, bot_y - 0.95), (u4_x - 1.1, bot_y - 0.95)], 0.25)
    # +9V routed cleanly along RIGHT outer border margin on B.Cu
    right_ch_x = hw - 1.8
    vias.append(ViaDef("+9V", round(buck_right_x + 12.15, 3), round(top_y - 4.4, 3), drill=0.35, size=0.7))
    ortho("+9V", "B.Cu", [(buck_right_x + 12.15, top_y - 4.4), (right_ch_x, top_y - 4.4), (right_ch_x, bot_y - 6.6), (j5_x - 1.25, bot_y - 6.6), (j5_x - 1.25, bot_y - 1.6)], 0.50)
    vias.append(ViaDef("+9V", round(j5_x - 1.25, 3), round(bot_y - 1.6, 3), drill=0.35, size=0.7))
    ortho("+9V", "F.Cu", [(j5_x - 1.875, bot_y - 1.6), (j5_x - 0.625, bot_y - 1.6)], 0.42)
    # Buck VBAT feeder: check FULL vertical corridor against ALL M3 holes before picking vb_rise_x!
    vb_feed_y = top_y - 5.2
    vb_rise_x = 0.0
    for cand_x in [0.0, shunt_x + 6.5, shunt_x + 10.5, 6.0, -6.0, -10.0, 10.0]:
        y_lo = 3.8 + (sh_n - 1) * sh_step
        span_h = max(vb_feed_y - y_lo, 2.0)
        if avoids_holes(cand_x, (y_lo + vb_feed_y) / 2.0, 1.5, span_h, pad=1.2):
            vb_rise_x = cand_x
            break
    ortho("VBAT", "F.Cu", [(shunt_x + 2.6, 3.8 + (sh_n - 1) * sh_step), (vb_rise_x, 3.8 + (sh_n - 1) * sh_step), (vb_rise_x, vb_feed_y), (buck_left_x - 11.4, vb_feed_y), (buck_left_x - 11.4, top_y - 4.9)], 0.50)
    ortho("VBAT", "F.Cu", [(vb_rise_x, vb_feed_y), (buck_right_x - 11.4, vb_feed_y), (buck_right_x - 11.4, top_y - 4.9)], 0.50)
    # Kelvin taps routed cleanly clear of ALL M3 holes (H1..H4), R_S1.2, and J3/J5/C_SRV!
    kel_in_x = -hw + 2.6
    kel_in_rise_x = shunt_x - 2.6
    for cand_x in [shunt_x - 2.6, shunt_x - 5.2, shunt_x - 7.8, j1_x + 6.0, kel_in_x]:
        span_k = max((core_y_max + 0.6) - 3.8, 2.0)
        if avoids_holes(cand_x, (3.8 + core_y_max + 0.6) / 2.0, 1.2, span_k, pad=0.8):
            kel_in_rise_x = cand_x
            break
    ortho("VBAT_IN", "F.Cu", [(shunt_x - 2.6, 3.8), (kel_in_rise_x, 3.8), (kel_in_rise_x, core_y_max + 0.6), (kel_in_x, core_y_max + 0.6), (kel_in_x, bot_y + 5.2), (u1_x + 7.15, bot_y + 5.2), (u1_x + 7.15, bot_y + 2.4)], 0.22)
    kel_bt_x = hw - 2.6
    ortho("VBAT", "F.Cu", [(vb_rise_x, 3.8), (vb_rise_x, core_y_max - 0.3), (kel_bt_x, core_y_max - 0.3), (kel_bt_x, bot_y + 4.4), (u1_x + 8.6, bot_y + 4.4), (u1_x + 8.6, bot_y - 1.6), (u1_x + 7.15, bot_y - 1.6)], 0.22)
    # Top GND rail at top_y + 6.4 (well above SW at top_y+5.1!) & Bottom GND rail ABOVE J3/J5 + RIGHT of J4!
    ortho("GND", "B.Cu", [(buck_left_x - 9.0, top_y + 6.4), (buck_right_x + 20.5, top_y + 6.4)], 0.55)
    ortho("GND", "B.Cu", [(u4_x - 4.0, bot_y + 3.6), (j5_x + 4.2, bot_y + 3.6), (j5_x + 4.2, -core_y_max + 2.0)], 0.55)
    ortho("GND", "B.Cu", [(j4_x - (n_pwm - 1) * 1.27, bot_y - 2.54), (j4_right_x, bot_y - 2.54), (j4_right_x, -core_y_max + 2.0)], 0.55)

    # 8. Double-Layer High-Current Copper Busbar Zones (F.Cu + B.Cu)
    #    ZERO-CROSSING ARCHITECTURE:
    #      - VBAT_IN: upper-left (y = +1.4 .. +core_y_max, x = -hw+3.4 .. shunt_x-1.2)
    #      - VBAT   : upper-right (y = +1.4 .. +core_y_max, x = shunt_x+1.2 .. hw-3.4)
    #      - GND    : full lower half (y = -core_y_max .. -1.4, x = -hw+3.4 .. hw-3.4)
    vbin_x0 = -hw + 3.4
    vbin_x1 = shunt_x - 1.2
    bus_x0 = shunt_x + 1.2
    bus_x1 = hw - 3.4
    gnd_x0 = -hw + 3.4
    gnd_x1 = hw - 3.4

    vbat_y0, vbat_y1 = 1.4, core_y_max
    gnd_y0, gnd_y1 = -core_y_max, -1.4

    for layer in ("F.Cu", "B.Cu"):
        zones.append(ZoneDef(f"VBAT_IN_{layer}", "VBAT_IN", layer, vbin_x0, vbat_y0, vbin_x1, vbat_y1, priority=3))
        zones.append(ZoneDef(f"VBAT_{layer}", "VBAT", layer, bus_x0, vbat_y0, bus_x1, vbat_y1, priority=2))
        zones.append(ZoneDef(f"GND_{layer}", "GND", layer, gnd_x0, gnd_y0, gnd_x1, gnd_y1, priority=1))

    # Update effective thermal width report if placed zone is wider than minimum (e.g. FW 45A!)
    actual_bus_h = vbat_y1 - vbat_y0
    if actual_bus_h > ipc.busbar_width_mm:
        # Still report IPC-2152 required width AND ensure cooling estimate reflects placed copper area
        a_cool_actual = 2.0 * (2.0 * (actual_bus_h * 1e-3)) * (ipc.busbar_length_mm * 1e-3) * 1.30
        ipc.delta_t_conv_cont_c = round(ipc.copper_loss_cont_w / max(12.0 * a_cool_actual, 1e-5), 1)

    # Clean internal copper spines inside their OWN zones (<=4.0 mm so never touches Edge.Cuts or M3 holes!)
    # Full current capacity is carried by the double-layer F.Cu + B.Cu busbar zones + stitching via arrays!
    backbone_w = min(4.0, max(2.5, actual_bus_h * 0.25))
    for layer in ("F.Cu", "B.Cu"):
        tracks.append(TrackDef("VBAT_IN", layer, j1_x, j1_pitch / 2.0, shunt_x - 2.6, j1_pitch / 2.0, backbone_w))
        if avoids_holes((shunt_x + esc_start_x) / 2.0, esc_dy, esc_start_x - shunt_x, backbone_w, pad=0.6):
            tracks.append(TrackDef("VBAT", layer, shunt_x + 2.6, esc_dy, esc_start_x, esc_dy, backbone_w))
        if avoids_holes((j1_x + esc_start_x) / 2.0, -esc_dy, esc_start_x - j1_x, backbone_w, pad=0.6):
            tracks.append(TrackDef("GND", layer, j1_x, -esc_dy, esc_start_x, -esc_dy, backbone_w))

    # Direct vertical stubs tying shunt right pads & J1- into zones (100% inside same-net zone)
    tracks.append(TrackDef("VBAT_IN", "F.Cu", shunt_x - 2.6, 3.8, shunt_x - 2.6, 3.8 + (sh_n - 1) * sh_step, 2.5))
    tracks.append(TrackDef("VBAT", "F.Cu", shunt_x + 2.6, 3.8, shunt_x + 2.6, max(esc_dy, 3.8 + (sh_n - 1) * sh_step), 2.5))
    tracks.append(TrackDef("GND", "F.Cu", j1_x, -j1_pitch / 2.0, j1_x, -esc_dy, 3.0))
    vbin_y0, vbin_y1 = vbat_y0, vbat_y1

    # 9. Thermal / Current Stitching Via Array (0.4 mm drill, 0.8 mm pad)
    def via_clear(vx: float, vy: float) -> bool:
        if not avoids_holes(vx, vy, 1.0, 1.0, pad=0.6):
            return False
        for c in comps:
            if c.ref.startswith("H"):
                continue
            for p in c.pads:
                px, py = c.x + p.x, c.y + p.y
                if abs(vx - px) < (p.w / 2.0 + 0.75) and abs(vy - py) < (p.h / 2.0 + 0.75):
                    return False
        for t in tracks:
            dx, dy = t.x2 - t.x1, t.y2 - t.y1
            seg_len2 = dx * dx + dy * dy
            u = 0.0 if seg_len2 < 1e-9 else max(0.0, min(1.0, ((vx - t.x1) * dx + (vy - t.y1) * dy) / seg_len2))
            cx, cy = t.x1 + u * dx, t.y1 + u * dy
            if t.width <= 1.2 and math.hypot(vx - cx, vy - cy) < (t.width / 2.0 + 0.75):
                return False
        return True

    def fill_zone_vias(net: str, x0: float, y0: float, x1: float, y1: float, target: int) -> int:
        mx0, my0, mx1, my1 = x0 + 1.4, y0 + 1.4, x1 - 1.4, y1 - 1.4
        area_w, area_h = max(mx1 - mx0, 1.0), max(my1 - my0, 1.0)
        # Solve spacing for target vias
        pitch = max(1.8, math.sqrt((area_w * area_h) / max(target, 1)))
        placed = 0
        for _ in range(6):
            cand: list[tuple[float, float]] = []
            nx = max(2, int(area_w / pitch) + 1)
            ny = max(2, int(area_h / pitch) + 1)
            xs = np.linspace(mx0, mx1, nx)
            ys = np.linspace(my0, my1, ny)
            for row_i, vy in enumerate(ys):
                offset = 0.0 if (row_i % 2 == 0) else min(pitch * 0.25, 0.8)
                for vx in xs:
                    vx2 = float(vx + offset)
                    if vx2 > mx1:
                        continue
                    if via_clear(vx2, float(vy)):
                        cand.append((vx2, float(vy)))
            if len(cand) >= target or pitch <= 1.35:
                # evenly subsample if too many
                if len(cand) > target * 1.35:
                    idxs = np.linspace(0, len(cand) - 1, int(target), dtype=int)
                    selected = [cand[i] for i in idxs]
                else:
                    selected = cand
                for vx, vy in selected:
                    vias.append(ViaDef(net, round(vx, 3), round(vy, 3), drill=ipc.via_drill_mm, size=ipc.via_pad_mm))
                placed = len(selected)
                break
            pitch *= 0.82
        return placed

    n_v_in = fill_zone_vias("VBAT_IN", vbin_x0, vbin_y0, vbin_x1, vbin_y1, ipc.via_count_per_rail)
    n_v_bt = fill_zone_vias("VBAT", bus_x0, vbat_y0, bus_x1, vbat_y1, ipc.via_count_per_rail)
    n_v_gn = fill_zone_vias("GND", gnd_x0, gnd_y0, gnd_x1, gnd_y1, ipc.via_count_per_rail)
    actual_vias = n_v_in + n_v_bt + n_v_gn
    if actual_vias < ipc.via_count:
        warnings.append(
            f"Placed {actual_vias} clear stitching vias (VBAT_IN={n_v_in}, VBAT={n_v_bt}, GND={n_v_gn}) "
            f"vs nominal target {ipc.via_count}; copper zones still meet busbar width."
        )
    ipc.via_count = actual_vias

    # 10. Collect unique nets
    net_set: set[str] = set()
    for c in comps:
        for p in c.pads:
            if p.net:
                net_set.add(p.net)
    for z in zones:
        net_set.add(z.net)
    for t in tracks:
        net_set.add(t.net)
    ordered_nets = [""] + sorted(net_set, key=lambda s: (0 if s in ("VBAT_IN", "VBAT", "GND", "+5V", "+9V", "+3V3") else 1, s))
    net_map = {n: i for i, n in enumerate(ordered_nets)}

    # 11. Real Sanity Audit: foreign pad overlaps, M3 hole collisions, & board boundaries!
    audit_issues = 0
    for c in comps:
        if abs(c.x) + c.body_w / 2.0 > hw + 0.5 or abs(c.y) + c.body_h / 2.0 > hh + 0.5:
            warnings.append(f"Outline margin notice: {c.ref} at ({c.x:.1f},{c.y:.1f}) extends close to edge.")
            audit_issues += 1
        if not c.ref.startswith("H") and not c.ref.startswith("J2_") and not avoids_holes(c.x, c.y, c.body_w, c.body_h, pad=0.0):
            warnings.append(f"M3 keepout notice: {c.ref} overlaps hole keepout radius.")
            audit_issues += 1

    # Check foreign-net zone violation for F.Cu power components (only non-THT/SMD inside wrong zone)
    for c in comps:
        if c.ref.startswith("H"):
            continue
        for p in c.pads:
            px, py = c.x + p.x, c.y + p.y
            for z in zones:
                if z.layer != "F.Cu" or z.net == p.net or not p.net:
                    continue
                if z.x0 < px < z.x1 and z.y0 < py < z.y1:
                    warnings.append(f"Foreign pad {c.ref}.{p.num} ({p.net}) inside {z.name} at ({px:.1f},{py:.1f})")
                    audit_issues += 1

    return {
        "name": name,
        "platform": platform,
        "cells": cells,
        "n_motors": n_motors,
        "n_servos": n_servos,
        "connector": connector,
        "board_w": round(bw, 2),
        "board_h": round(bh, 2),
        "standoff_x": round(sx, 2),
        "standoff_y": round(sy, 2),
        "corner_r": 2.5,
        "components": comps,
        "zones": zones,
        "tracks": tracks,
        "vias": vias,
        "nets": ordered_nets,
        "net_map": net_map,
        "warnings": warnings,
        "audit_issues": audit_issues,
        "ipc": ipc,
        "via_counts_by_net": {"VBAT_IN": n_v_in, "VBAT": n_v_bt, "GND": n_v_gn},
    }


# =============================================================================
# 3. KiCad 8/9/10 Project, Schematic, and PCB Writers
# =============================================================================

def write_kicad_pro(out_path: Path, design: dict[str, Any]) -> None:
    name = design["name"]
    ipc: IPC2152Result = design["ipc"]
    proj = {
        "board": {
            "3dviewports": [],
            "design_settings": {
                "defaults": {
                    "board_outline_line_width": 0.15,
                    "copper_line_width": 0.25,
                    "copper_text_size_h": 1.5,
                    "copper_text_size_v": 1.5,
                    "copper_text_thickness": 0.3,
                    "silk_line_width": 0.15,
                    "silk_text_size_h": 1.0,
                    "silk_text_size_v": 1.0,
                    "silk_text_thickness": 0.15,
                },
                "rules": {
                    "min_clearance": 0.18,
                    "min_copper_edge_clearance": 0.30,
                    "min_hole_clearance": 0.25,
                    "min_hole_to_hole": 0.25,
                    "min_through_hole_diameter": 0.25,
                    "min_track_width": 0.18,
                    "min_via_annular_width": 0.125,
                    "min_via_diameter": 0.55,
                },
                "track_widths": [0.0, 0.25, 0.35, 0.8, 1.2, 2.5, 4.0],
                "via_dimensions": [{"diameter": 0.0, "drill": 0.0}, {"diameter": 0.8, "drill": 0.4}, {"diameter": 0.6, "drill": 0.3}],
            },
            "layer_presets": [],
        },
        "meta": {
            "filename": f"{name}.kicad_pro",
            "version": 1,
        },
        "net_settings": {
            "classes": [
                {
                    "bus_width": 12,
                    "clearance": 0.18,
                    "diff_pair_gap": 0.25,
                    "diff_pair_via_gap": 0.25,
                    "diff_pair_width": 0.2,
                    "line_style": 0,
                    "microvia_diameter": 0.3,
                    "microvia_drill": 0.1,
                    "name": "Default",
                    "pcb_color": "rgba(0, 0, 0, 0.000)",
                    "schematic_color": "rgba(0, 0, 0, 0.000)",
                    "track_width": 0.25,
                    "via_diameter": 0.6,
                    "via_drill": 0.3,
                    "wire_width": 6,
                },
                {
                    "clearance": 0.18,
                    "name": "HighCurrent",
                    "track_width": min(ipc.busbar_width_mm, 8.0),
                    "via_diameter": 0.8,
                    "via_drill": 0.4,
                    "wire_width": 12,
                },
                {
                    "clearance": 0.18,
                    "name": "Power",
                    "track_width": 0.8,
                    "via_diameter": 0.6,
                    "via_drill": 0.3,
                    "wire_width": 8,
                },
            ],
            "netclass_assignments": {
                "VBAT_IN": ["HighCurrent"],
                "VBAT": ["HighCurrent"],
                "GND": ["HighCurrent"],
                "+5V": ["Power"],
                "+9V": ["Power"],
                "+3V3": ["Power"],
            },
        },
        "pcbnew": {"last_paths": {"gencad": "", "idf": "", "netlist": "", "specctra_dsn": "", "step": "", "vrml": ""}},
        "schematic": {"annotate_start_num": 0, "drawing": {"default_line_thickness": 6.0, "default_text_size": 50.0}},
        "text_variables": {
            "PLATFORM": design["platform"],
            "CELLS": f"{design['cells']}S",
            "PEAK_CURRENT_A": f"{ipc.peak_current_a:.0f}A",
            "COPPER_OZ": f"{ipc.copper_oz:.1f}oz",
            "BUSBAR_WIDTH_MM": f"{ipc.busbar_width_mm:.1f}mm",
        },
    }
    out_path.write_text(json.dumps(proj, indent=2), encoding="utf-8")


def _sch_lib_pin(ptype: str, px: float, py: float, angle: int, length: float,
                 pname: str, pnum: str) -> str:
    return (
        f'          (pin {ptype} line (at {px:.2f} {py:.2f} {angle}) (length {length:.2f})\n'
        f'            (name {sexp_str(pname)} (effects (font (size 1.0 1.0))))\n'
        f'            (number {sexp_str(pnum)} (effects (font (size 1.0 1.0))))\n'
        f'          )\n'
    )


def _sch_box_symbol(lib_id: str, short_name: str, half_w: float, half_h: float,
                    left_pins: list[tuple[str, str, str]],
                    right_pins: list[tuple[str, str, str]],
                    ref_prefix: str = "U", power: bool = False) -> str:
    # Build KiCad 8/9/10 valid lib_symbol S-expression
    plen = 2.54
    lines = [
        f'    (symbol {sexp_str(lib_id)} (pin_names (offset 0.762)) (in_bom yes) (on_board yes)',
    ]
    if power:
        lines.append('      (power)')
    lines.extend([
        f'      (property "Reference" {sexp_str(ref_prefix)} (at 0 {half_h + 1.9:.2f} 0) (effects (font (size 1.27 1.27))))',
        f'      (property "Value" {sexp_str(short_name)} (at 0 {-half_h - 1.9:.2f} 0) (effects (font (size 1.27 1.27))))',
        f'      (symbol "{short_name}_0_1"',
        f'        (rectangle (start {-half_w:.2f} {half_h:.2f}) (end {half_w:.2f} {-half_h:.2f})',
        '          (stroke (width 0.254) (type default)) (fill (type background)))',
        '      )',
        f'      (symbol "{short_name}_1_1"',
    ])
    def pin_offsets(n: int) -> list[float]:
        # Exact 2.54 mm (100 mil) KiCad grid spacing!
        if n <= 1:
            return [0.0]
        return [round(((n - 1) * 2.54) / 2.0 - i * 2.54, 4) for i in range(n)]

    if left_pins:
        for (pnum, pname, ptype), py in zip(left_pins, pin_offsets(len(left_pins))):
            lines.append(_sch_lib_pin(ptype, -half_w - plen, float(py), 0, plen, pname, pnum).rstrip("\n"))
    if right_pins:
        for (pnum, pname, ptype), py in zip(right_pins, pin_offsets(len(right_pins))):
            lines.append(_sch_lib_pin(ptype, half_w + plen, float(py), 180, plen, pname, pnum).rstrip("\n"))
    lines.append('      )')
    lines.append('    )')
    return "\n".join(lines)


def _sch_2pin_symbol(lib_id: str, short_name: str, ref_prefix: str, kind: str) -> str:
    lines = [
        f'    (symbol {sexp_str(lib_id)} (pin_numbers hide) (pin_names (offset 0.254) hide) (in_bom yes) (on_board yes)',
        f'      (property "Reference" {sexp_str(ref_prefix)} (at 2.0 1.2 0) (effects (font (size 1.1 1.1)) (justify left)))',
        f'      (property "Value" {sexp_str(short_name)} (at 2.0 -1.2 0) (effects (font (size 1.0 1.0)) (justify left)))',
        f'      (symbol "{short_name}_0_1"',
    ]
    if kind == "R":
        lines.append('        (rectangle (start -1.016 -2.54) (end 1.016 2.54) (stroke (width 0.254) (type default)) (fill (type none)))')
    elif kind == "C":
        lines.append('        (polyline (pts (xy -2.032 0.762) (xy 2.032 0.762)) (stroke (width 0.4) (type default)) (fill (type none)))')
        lines.append('        (polyline (pts (xy -2.032 -0.762) (xy 2.032 -0.762)) (stroke (width 0.4) (type default)) (fill (type none)))')
    elif kind == "CP":
        lines.append('        (rectangle (start -2.032 0.508) (end 2.032 1.016) (stroke (width 0.254) (type default)) (fill (type none)))')
        lines.append('        (rectangle (start -2.032 -1.016) (end 2.032 -0.508) (stroke (width 0.254) (type default)) (fill (type outline)))')
        lines.append('        (polyline (pts (xy -1.5 1.8) (xy -0.5 1.8)) (stroke (width 0.2) (type default)) (fill (type none)))')
        lines.append('        (polyline (pts (xy -1.0 1.3) (xy -1.0 2.3)) (stroke (width 0.2) (type default)) (fill (type none)))')
    elif kind == "L":
        lines.append('        (arc (start 0 2.54) (mid 0.9 1.9) (end 0 1.27) (stroke (width 0.254) (type default)) (fill (type none)))')
        lines.append('        (arc (start 0 1.27) (mid 0.9 0.635) (end 0 0) (stroke (width 0.254) (type default)) (fill (type none)))')
        lines.append('        (arc (start 0 0) (mid 0.9 -0.635) (end 0 -1.27) (stroke (width 0.254) (type default)) (fill (type none)))')
        lines.append('        (arc (start 0 -1.27) (mid 0.9 -1.9) (end 0 -2.54) (stroke (width 0.254) (type default)) (fill (type none)))')
    else:  # TVS / LED
        lines.append('        (polyline (pts (xy -1.27 -1.27) (xy 1.27 -1.27) (xy 0 1.27) (xy -1.27 -1.27)) (stroke (width 0.254) (type default)) (fill (type none)))')
        lines.append('        (polyline (pts (xy -1.52 1.27) (xy 1.52 1.27)) (stroke (width 0.254) (type default)) (fill (type none)))')
    lines.extend([
        '      )',
        f'      (symbol "{short_name}_1_1"',
        _sch_lib_pin("passive", 0.0, 5.08, 270, 2.54 if kind in ("R", "L") else 4.06, "1", "1").rstrip("\n"),
        _sch_lib_pin("passive", 0.0, -5.08, 90, 2.54 if kind in ("R", "L") else 4.06, "2", "2").rstrip("\n"),
        '      )',
        '    )',
    ])
    return "\n".join(lines)


def _sch_pwr_symbol(name: str, is_gnd: bool = False, is_flag: bool = False) -> str:
    lib_id = f"power:{name}"
    ptype = "power_out" if is_flag else "power_in"
    lines = [
        f'    (symbol {sexp_str(lib_id)} (power) (pin_names (offset 0)) (in_bom yes) (on_board yes)',
        f'      (property "Reference" "#FLG" (at 0 2.5 0) (effects (font (size 1.0 1.0)) hide))' if is_flag else
        f'      (property "Reference" "#PWR" (at 0 -3.8 0) (effects (font (size 1.0 1.0)) hide))',
        f'      (property "Value" {sexp_str(name)} (at 0 {2.6 if not is_gnd else -2.6:.2f} 0) (effects (font (size 1.1 1.1))))',
        f'      (symbol "{name}_0_1"',
    ]
    if is_gnd:
        lines.append('        (polyline (pts (xy 0 0) (xy 0 -1.27) (xy 1.27 -1.27) (xy 0 -2.54) (xy -1.27 -1.27) (xy 0 -1.27)) (stroke (width 0.2) (type default)) (fill (type none)))')
    elif is_flag:
        lines.append('        (polyline (pts (xy 0 0) (xy 0 1.27) (xy -1.0 2.0) (xy 0 2.75) (xy 1.0 2.0) (xy 0 1.27)) (stroke (width 0.2) (type default)) (fill (type none)))')
    else:
        lines.append('        (polyline (pts (xy -0.762 1.27) (xy 0 2.54) (xy 0.762 1.27)) (stroke (width 0.2) (type default)) (fill (type none)))')
        lines.append('        (polyline (pts (xy 0 0) (xy 0 2.54)) (stroke (width 0.2) (type default)) (fill (type none)))')
    lines.extend([
        '      )',
        f'      (symbol "{name}_1_1"',
        f'        (pin {ptype} line (at 0 0 90) (length 0) hide (name {sexp_str(name)} (effects (font (size 1.0 1.0)))) (number "1" (effects (font (size 1.0 1.0)))))',
        '      )',
        '    )',
    ])
    return "\n".join(lines)


def write_kicad_sch(out_path: Path, design: dict[str, Any]) -> None:
    name = design["name"]
    ipc: IPC2152Result = design["ipc"]
    root_uuid = det_uuid(f"sch_root:{name}")
    comps: dict[str, Component] = {c.ref: c for c in design["components"]}

    # Build real schematic sheet (A3 landscape 420 x 297 mm, Y down)
    lib_defs = [
        _sch_2pin_symbol("UAV:R", "R", "R", "R"),
        _sch_2pin_symbol("UAV:C", "C", "C", "C"),
        _sch_2pin_symbol("UAV:CP", "CP", "C", "CP"),
        _sch_2pin_symbol("UAV:L", "L", "L", "L"),
        _sch_2pin_symbol("UAV:D_TVS", "D_TVS", "D", "TVS"),
        _sch_2pin_symbol("UAV:LED", "LED", "D", "LED"),
        _sch_box_symbol("UAV:CONN2", "CONN2", 5.08, 3.81, [], [("1", "+", "passive"), ("2", "-", "passive")], "J"),
        _sch_box_symbol("UAV:INA226", "INA226", 8.89, 8.89,
                        [("10", "IN+", "input"), ("9", "IN-", "input"), ("8", "VBUS", "input"), ("1", "A1", "input"), ("2", "A0", "input")],
                        [("6", "VS", "power_in"), ("7", "GND", "power_in"), ("4", "SDA", "bidirectional"), ("5", "SCL", "bidirectional"), ("3", "ALERT", "output")], "U"),
        _sch_box_symbol("UAV:LMR33630", "LMR33630", 8.89, 7.62,
                        [("2", "VIN", "power_in"), ("3", "EN", "input"), ("1", "PGND", "power_in"), ("9", "EP", "power_in")],
                        [("7", "BOOT", "passive"), ("8", "SW", "power_out"), ("5", "FB", "input"), ("4", "PG", "output"), ("6", "VCC", "passive")], "U"),
        _sch_box_symbol("UAV:AP2112K", "AP2112K", 6.35, 5.08,
                        [("1", "VIN", "power_in"), ("3", "EN", "input"), ("2", "GND", "power_in")],
                        [("5", "VOUT", "power_out"), ("4", "NC", "no_connect")], "U"),
        _sch_box_symbol("UAV:JST6", "JST6", 6.35, 8.89,
                        [("1", "+5V", "passive"), ("2", "+5V", "passive"), ("3", "SCL", "passive"), ("4", "SDA", "passive"), ("5", "GND", "passive"), ("6", "GND", "passive")], [], "J"),
        _sch_box_symbol("UAV:JST4", "JST4", 6.35, 6.35,
                        [("1", "+9V", "passive"), ("2", "+9V", "passive"), ("3", "GND", "passive"), ("4", "GND", "passive")], [], "J"),
        _sch_box_symbol("UAV:PWM_HDR", "PWM_HDR", 7.62, 6.35,
                        [("1", "SIG", "passive"), ("2", "+5V", "passive"), ("3", "GND", "passive")], [], "J"),
        _sch_pwr_symbol("GND", is_gnd=True),
        _sch_pwr_symbol("VBAT_IN"),
        _sch_pwr_symbol("VBAT"),
        _sch_pwr_symbol("+5V"),
        _sch_pwr_symbol("+9V"),
        _sch_pwr_symbol("+3V3"),
        _sch_pwr_symbol("PWR_FLAG", is_flag=True),
    ]

    placed_syms: list[str] = []
    wires: list[str] = []
    junctions: list[str] = []
    labels: list[str] = []
    no_connects: list[str] = []
    pwr_counter = 0

    def wire(x1: float, y1: float, x2: float, y2: float) -> None:
        if abs(x1 - x2) > 0.01 and abs(y1 - y2) > 0.01:
            # enforce orthogonal L-route
            wires.append(f'  (wire (pts (xy {x1:.2f} {y1:.2f}) (xy {x2:.2f} {y1:.2f})) (stroke (width 0.25) (type default)) (uuid {sexp_str(det_uuid(f"w:{len(wires)}:a:{x1}:{y1}:{x2}"))}))')
            wires.append(f'  (wire (pts (xy {x2:.2f} {y1:.2f}) (xy {x2:.2f} {y2:.2f})) (stroke (width 0.25) (type default)) (uuid {sexp_str(det_uuid(f"w:{len(wires)}:b:{x2}:{y1}:{y2}"))}))')
        else:
            wires.append(f'  (wire (pts (xy {x1:.2f} {y1:.2f}) (xy {x2:.2f} {y2:.2f})) (stroke (width 0.25) (type default)) (uuid {sexp_str(det_uuid(f"w:{len(wires)}:{x1}:{y1}:{x2}:{y2}"))}))')

    def junc(x: float, y: float) -> None:
        junctions.append(f'  (junction (at {x:.2f} {y:.2f}) (diameter 1.0) (color 0 0 0 0) (uuid {sexp_str(det_uuid(f"j:{len(junctions)}:{x}:{y}"))}))')

    def glabel(text: str, x: float, y: float, angle: int = 0) -> None:
        labels.append(
            f'  (global_label {sexp_str(text)} (shape passive) (at {x:.2f} {y:.2f} {angle}) (fields_autoplaced yes)\n'
            f'    (effects (font (size 1.1 1.1)) (justify {"right" if angle == 180 else "left"}))\n'
            f'    (uuid {sexp_str(det_uuid(f"gl:{len(labels)}:{text}:{x}:{y}"))})\n'
            f'  )'
        )

    def nc(x: float, y: float) -> None:
        no_connects.append(f'  (no_connect (at {x:.2f} {y:.2f}) (uuid {sexp_str(det_uuid(f"nc:{len(no_connects)}:{x}:{y}"))}))')

    def add_sym(lib_id: str, ref: str, val: str, fp: str, mpn: str, x: float, y: float,
                pins: list[str], rot: int = 0, is_pwr: bool = False) -> None:
        u = det_uuid(f"sym:{name}:{ref}:{x}:{y}")
        lines = [
            f'  (symbol (lib_id {sexp_str(lib_id)}) (at {x:.2f} {y:.2f} {rot}) (unit 1)',
            '    (in_bom yes) (on_board yes) (dnp no)',
            f'    (uuid {sexp_str(u)})',
            f'    (property "Reference" {sexp_str(ref)} (at {x + 2.5:.2f} {y - 2.0:.2f} 0) (effects (font (size 1.1 1.1)) (justify left){" hide" if is_pwr else ""}))',
            f'    (property "Value" {sexp_str(val)} (at {x + 2.5:.2f} {y + 1.5:.2f} 0) (effects (font (size 1.0 1.0)) (justify left)))',
            f'    (property "Footprint" {sexp_str(fp)} (at {x:.2f} {y:.2f} 0) (effects (font (size 1.0 1.0)) hide))',
            f'    (property "Datasheet" "~" (at {x:.2f} {y:.2f} 0) (effects (font (size 1.0 1.0)) hide))',
        ]
        if mpn:
            lines.append(f'    (property "MPN" {sexp_str(mpn)} (at {x:.2f} {y:.2f} 0) (effects (font (size 1.0 1.0)) hide))')
        for p in pins:
            lines.append(f'    (pin {sexp_str(p)} (uuid {sexp_str(det_uuid(f"sp:{ref}:{p}:{x}:{y}"))}))')
        lines.extend([
            f'    (instances (project {sexp_str(name)} (path "/{root_uuid}" (reference {sexp_str(ref)}) (unit 1))))',
            '  )',
        ])
        placed_syms.append("\n".join(lines))

    def add_pwr(pwr_name: str, x: float, y: float) -> None:
        nonlocal pwr_counter
        pwr_counter += 1
        ref = f"#FLG{pwr_counter:02d}" if pwr_name == "PWR_FLAG" else f"#PWR{pwr_counter:02d}"
        add_sym(f"power:{pwr_name}", ref, pwr_name, "", "", x, y, ["1"], rot=0, is_pwr=True)

    def g(k: float) -> float:
        return round(k * 2.54, 4)

    def ghalf(k: float) -> float:
        return round(k * 1.27, 4)

    # Helper to draw horizontal 2-pin symbol rotated 90 deg (pin 1 at x-5.08, pin 2 at x+5.08)
    def add_2pin_h(lib_id: str, ref: str, x: float, y: float) -> None:
        c = comps[ref]
        add_sym(lib_id, ref, c.value, c.kicad_fp, c.mpn, x, y, ["1", "2"], rot=90)

    def add_2pin_v(lib_id: str, ref: str, x: float, y: float) -> None:
        c = comps[ref]
        add_sym(lib_id, ref, c.value, c.kicad_fp, c.mpn, x, y, ["1", "2"], rot=0)

    # ---------------- Block 1: Power Entry, TVS, Bulk Caps & Shunt Array (ALL on 1.27 mm grid!) ----------------
    j1x, j1y = g(14), g(23)  # (35.56, 58.42)
    add_sym("UAV:CONN2", "J1", comps["J1"].value, comps["J1"].kicad_fp, comps["J1"].mpn, j1x, j1y, ["1", "2"])
    j1_px = round(j1x + 7.62, 4)
    j1_p1y = round(j1y - 1.27, 4)
    j1_p2y = round(j1y + 1.27, 4)
    # Dynamic GND rail height so 4+ parallel shunts (R1A..R1D at 168A+) NEVER hit rail_gnd_y!
    sh_refs = [c.ref for c in design["components"] if c.category == "Shunt"]
    rail_in_y = g(19)   # 48.26
    rail_gnd_k = max(31, 19 + len(sh_refs) * 4 + 2)
    rail_gnd_y = g(rail_gnd_k)
    j1_tx = g(19)       # 48.26

    wire(j1_px, j1_p1y, j1_tx, j1_p1y)
    wire(j1_tx, j1_p1y, j1_tx, rail_in_y)
    add_pwr("PWR_FLAG", j1_tx, rail_in_y)
    junc(j1_tx, rail_in_y)
    wire(j1_tx, rail_in_y, g(52), rail_in_y)
    add_pwr("VBAT_IN", g(21), rail_in_y)
    junc(g(21), rail_in_y)

    wire(j1_px, j1_p2y, j1_tx, j1_p2y)
    wire(j1_tx, j1_p2y, j1_tx, rail_gnd_y)
    add_pwr("GND", j1_tx, rail_gnd_y)
    junc(j1_tx, rail_gnd_y)
    wire(j1_tx, rail_gnd_y, g(52), rail_gnd_y)
    add_pwr("PWR_FLAG", g(21), rail_gnd_y)
    junc(g(21), rail_gnd_y)

    # TVS D1 + Bulk C1 (+ C2 if present), centered at y = g(25)=63.50 -> pins 58.42 & 68.58
    sh_cols = [("UAV:D_TVS", "D1", g(26)), ("UAV:CP", "C1", g(33))]
    if "C2" in comps:
        sh_cols.append(("UAV:CP", "C2", g(40)))
    for lib_id, ref, sx in sh_cols:
        add_2pin_v(lib_id, ref, sx, g(25))
        wire(sx, rail_in_y, sx, g(23))
        junc(sx, rail_in_y)
        wire(sx, g(27), sx, rail_gnd_y)
        junc(sx, rail_gnd_y)

    # Shunt resistor array bridging VBAT_IN (g52) -> VBAT (g62), strictly above rail_gnd_y!
    sh_ys = [round(rail_in_y + i * g(4), 4) for i in range(len(sh_refs))]
    for ref, sy in zip(sh_refs, sh_ys):
        add_2pin_h("UAV:R", ref, g(57), sy)
        wire(g(52), sy, g(55), sy)
        wire(g(59), sy, g(62), sy)
        if sy > rail_in_y:
            wire(g(52), sh_ys[0], g(52), sy)
            wire(g(62), sh_ys[0], g(62), sy)
            junc(g(52), sy)
            junc(g(62), sy)
    wire(g(62), rail_in_y, g(81), rail_in_y)
    add_pwr("VBAT", g(65), rail_in_y)
    junc(g(65), rail_in_y)
    add_pwr("PWR_FLAG", g(67), rail_in_y)
    junc(g(67), rail_in_y)
    # HF MLCC C3, C4
    for ref, cx in [("C3", g(69)), ("C4", g(74))]:
        add_2pin_v("UAV:C", ref, cx, g(25))
        wire(cx, rail_in_y, cx, g(23))
        junc(cx, rail_in_y)
        wire(cx, g(27), cx, rail_gnd_y)
        junc(cx, rail_gnd_y)
    wire(g(52), rail_gnd_y, g(81), rail_gnd_y)
    # VBAT LED
    add_2pin_v("UAV:R", "R_LED3", g(81), g(22))
    add_2pin_v("UAV:LED", "D4", g(81), g(27))
    wire(g(81), rail_in_y, g(81), g(20))
    wire(g(81), g(24), g(81), g(25))
    wire(g(81), g(29), g(81), rail_gnd_y)

    # ---------------- Block 2: Dual Buck Regulators (U2 5V 3A, U3 9V 2A) — exact 1.27 mm grid! ----------------
    def draw_buck(idx: int, gx: int, gy: int, out_net: str) -> None:
        bx, by = g(gx), g(gy)
        b = 5 if idx == 2 else 9
        cin_ref, cboot_ref, cout1_ref, cout2_ref = f"C{b}", f"C{b+1}", f"C{b+2}", f"C{b+3}"
        rfb1_ref, rfb2_ref = f"R_FB{1 if idx == 2 else 3}", f"R_FB{2 if idx == 2 else 4}"
        ren_ref, d_ref, rled_ref, lref, uref = f"R_EN{idx-1}", f"D{idx}", f"R_LED{idx-1}", f"L{idx-1}", f"U{idx}"

        add_sym("UAV:LMR33630", uref, comps[uref].value, comps[uref].kicad_fp, comps[uref].mpn,
                bx, by, ["1", "2", "3", "4", "5", "6", "7", "8", "9"])
        lx = round(bx - 11.43, 4)  # half-grid!
        rx = round(bx + 11.43, 4)
        # Left 4 pins: exact 2.54 mm spacing centered -> [+3.81, +1.27, -1.27, -3.81] -> sheet Y: [-3.81, -1.27, +1.27, +3.81]
        lys = [round(by - 3.81, 4), round(by - 1.27, 4), round(by + 1.27, 4), round(by + 3.81, 4)]
        # Right 5 pins: exact 2.54 mm spacing centered -> [+5.08, +2.54, 0, -2.54, -5.08]
        rys = [round(by - 5.08, 4), round(by - 2.54, 4), round(by, 4), round(by + 2.54, 4), round(by + 5.08, 4)]
        gnd_y = round(by + 20.32, 4)
        # Align VIN / CIN / EN on exact 1.27 mm grid
        cin_x = round(lx - 8.89, 4)
        ren_x = round(lx - 3.81, 4)
        gnd_x = round(lx - 1.27, 4)
        wire(lx, lys[0], cin_x, lys[0])
        add_pwr("VBAT", cin_x, lys[0])
        junc(cin_x, lys[0])
        add_2pin_v("UAV:C", cin_ref, cin_x, round(lys[0] + 10.16, 4))
        wire(cin_x, lys[0], cin_x, round(lys[0] + 5.08, 4))
        wire(cin_x, round(lys[0] + 15.24, 4), cin_x, gnd_y)
        # EN pull-up
        add_2pin_v("UAV:R", ren_ref, ren_x, round(lys[0] - 7.62, 4))
        wire(ren_x, round(lys[0] - 12.70, 4), ren_x, round(lys[0] - 13.97, 4))
        add_pwr("VBAT", ren_x, round(lys[0] - 13.97, 4))
        wire(ren_x, round(lys[0] - 2.54, 4), ren_x, lys[1])
        wire(ren_x, lys[1], lx, lys[1])
        # PGND + EP -> GND
        wire(lx, lys[2], gnd_x, lys[2])
        wire(lx, lys[3], gnd_x, lys[3])
        wire(gnd_x, lys[2], gnd_x, gnd_y)
        junc(gnd_x, lys[3])
        junc(gnd_x, gnd_y)
        # GND bottom bus spanning left C_IN to right LED
        out_x = round(rx + 21.59, 4)
        out2_x = round(out_x + 5.08, 4)
        led_x = round(out_x + 10.16, 4)
        fb_x = round(rx + 5.08, 4)
        wire(cin_x, gnd_y, led_x, gnd_y)
        add_pwr("GND", gnd_x, gnd_y)
        # BOOT + SW + Inductor
        cboot_x = round(rx + 6.35, 4)
        add_2pin_v("UAV:C", cboot_ref, cboot_x, round(rys[0] - 5.08, 4))
        wire(rx, rys[0], cboot_x, rys[0])
        wire(rx, rys[1], round(rx + 8.89, 4), rys[1])
        add_2pin_h("UAV:L", lref, round(rx + 13.97, 4), rys[1])
        wire(round(rx + 19.05, 4), rys[1], led_x, rys[1])
        add_pwr(out_net, out_x, rys[1])
        junc(out_x, rys[1])
        add_pwr("PWR_FLAG", round(out_x + 2.54, 4), rys[1])
        junc(round(out_x + 2.54, 4), rys[1])
        # Connect C_BOOT pin 1 (rys[0]-10.16) cleanly onto SW node (rx+8.89, rys[1])
        wire(cboot_x, round(rys[0] - 10.16, 4), round(rx + 8.89, 4), round(rys[0] - 10.16, 4))
        wire(round(rx + 8.89, 4), round(rys[0] - 10.16, 4), round(rx + 8.89, 4), rys[1])
        junc(round(rx + 8.89, 4), rys[1])
        # Output caps
        for cref, cx_o in [(cout1_ref, out_x), (cout2_ref, out2_x)]:
            add_2pin_v("UAV:C", cref, cx_o, round(rys[1] + 10.16, 4))
            wire(cx_o, rys[1], cx_o, round(rys[1] + 5.08, 4))
            junc(cx_o, rys[1])
            wire(cx_o, round(rys[1] + 15.24, 4), cx_o, gnd_y)
            junc(cx_o, gnd_y)
        # FB divider: U.FB (rx, by) taps the mid-node (fb_x, by+10.16); R_FB1 top=out_net, R_FB2 bot=gnd_y!
        add_2pin_v("UAV:R", rfb1_ref, fb_x, round(by + 5.08, 4))
        add_2pin_v("UAV:R", rfb2_ref, fb_x, round(by + 15.24, 4))
        add_pwr(out_net, fb_x, by)
        wire(rx, by, round(fb_x - 2.54, 4), by)
        wire(round(fb_x - 2.54, 4), by, round(fb_x - 2.54, 4), round(by + 10.16, 4))
        wire(round(fb_x - 2.54, 4), round(by + 10.16, 4), fb_x, round(by + 10.16, 4))
        junc(fb_x, round(by + 10.16, 4))
        junc(fb_x, gnd_y)
        # LED indicator (rys[1] = by-2.54 -> R_LED center by+5.08 [0..10.16], LED center by+15.24 [10.16..20.32=gnd_y])
        add_2pin_v("UAV:R", rled_ref, led_x, round(by + 5.08, 4))
        add_2pin_v("UAV:LED", d_ref, led_x, round(by + 15.24, 4))
        wire(led_x, rys[1], led_x, by)
        junc(led_x, gnd_y)
        # PG unused + VCC -> GND
        nc(rx, rys[3])
        wire(rx, rys[4], round(rx + 1.27, 4), rys[4])
        add_pwr("GND", round(rx + 1.27, 4), rys[4])

    # Set draw_buck vertical span so R_FB2.2 (by+20.32) and D2.2 (by+20.32) meet gnd_y cleanly!
    # Note: rys[1] = by - 2.54 => D_LED center = by+15.24 => D_LED bottom = by+20.32 = gnd_y!
    # Let's tweak only those offsets cleanly right above? No, let's fix draw_buck cleanly in the next step!
    draw_buck(2, 114, 23, "+5V")
    draw_buck(3, 114, 52, "+9V")

    # ---------------- Block 3: U4 3.3V LDO & U1 INA226 Kelvin Current Sensor ----------------
    u4x, u4y = g(24), g(55)
    add_sym("UAV:AP2112K", "U4", comps["U4"].value, comps["U4"].kicad_fp, comps["U4"].mpn,
            u4x, u4y, ["1", "2", "3", "4", "5"])
    u4lx, u4rx = round(u4x - 8.89, 4), round(u4x + 8.89, 4)
    u4_vin_y, u4_en_y, u4_gnd_y = round(u4y - 2.54, 4), u4y, round(u4y + 2.54, 4)
    wire(u4lx, u4_vin_y, round(u4lx - 10.16, 4), u4_vin_y)
    add_pwr("+5V", round(u4lx - 10.16, 4), u4_vin_y)
    wire(u4lx, u4_en_y, round(u4lx - 2.54, 4), u4_en_y)
    wire(round(u4lx - 2.54, 4), u4_en_y, round(u4lx - 2.54, 4), u4_vin_y)
    junc(round(u4lx - 2.54, 4), u4_vin_y)
    wire(u4lx, u4_gnd_y, round(u4lx - 1.27, 4), u4_gnd_y)
    add_pwr("GND", round(u4lx - 1.27, 4), u4_gnd_y)

    # U4 VOUT = +3V3 (already power_out, no redundant PWR_FLAG needed!)
    u4_out_y, u4_nc_y = round(u4y - 1.27, 4), round(u4y + 1.27, 4)
    wire(u4rx, u4_out_y, round(u4rx + 10.16, 4), u4_out_y)
    add_pwr("+3V3", round(u4rx + 5.08, 4), u4_out_y)
    junc(round(u4rx + 5.08, 4), u4_out_y)
    nc(u4rx, u4_nc_y)
    c13x = round(u4lx - 7.62, 4)
    add_2pin_v("UAV:C", "C13", c13x, round(u4_vin_y + 5.08, 4))
    junc(c13x, u4_vin_y)
    add_pwr("GND", c13x, round(u4_vin_y + 10.16, 4))
    c14x = round(u4rx + 10.16, 4)
    add_2pin_v("UAV:C", "C14", c14x, round(u4_out_y + 5.08, 4))
    junc(c14x, u4_out_y)
    add_pwr("GND", c14x, round(u4_out_y + 10.16, 4))

    # INA226 + Kelvin filters R_S1/R_S2 + pull-ups R_PU1/R_PU2
    u1sx, u1sy = g(58), g(56)
    add_sym("UAV:INA226", "U1", comps["U1"].value, comps["U1"].kicad_fp, comps["U1"].mpn,
            u1sx, u1sy, ["1", "2", "3", "4", "5", "6", "7", "8", "9", "10"])
    u1_lx, u1_rx = round(u1sx - 11.43, 4), round(u1sx + 11.43, 4)
    u1_ys = [round(u1sy - 5.08, 4), round(u1sy - 2.54, 4), u1sy, round(u1sy + 2.54, 4), round(u1sy + 5.08, 4)]
    add_2pin_h("UAV:R", "R_S1", round(u1_lx - 7.62, 4), u1_ys[0])
    wire(round(u1_lx - 2.54, 4), u1_ys[0], u1_lx, u1_ys[0])
    glabel("VBAT_IN", round(u1_lx - 12.70, 4), u1_ys[0], 180)
    add_2pin_h("UAV:R", "R_S2", round(u1_lx - 7.62, 4), u1_ys[1])
    wire(round(u1_lx - 2.54, 4), u1_ys[1], u1_lx, u1_ys[1])
    glabel("VBAT", round(u1_lx - 12.70, 4), u1_ys[1], 180)
    wire(u1_lx, u1_ys[2], round(u1_lx - 5.08, 4), u1_ys[2])
    add_pwr("VBAT", round(u1_lx - 5.08, 4), u1_ys[2])
    wire(u1_lx, u1_ys[3], round(u1_lx - 2.54, 4), u1_ys[3])
    wire(u1_lx, u1_ys[4], round(u1_lx - 2.54, 4), u1_ys[4])
    wire(round(u1_lx - 2.54, 4), u1_ys[3], round(u1_lx - 2.54, 4), round(u1_ys[4] + 2.54, 4))
    junc(round(u1_lx - 2.54, 4), u1_ys[4])
    add_pwr("GND", round(u1_lx - 2.54, 4), round(u1_ys[4] + 2.54, 4))
    # Right side: VS(+3V3)+C_U1, GND, SDA/SCL + pull-ups, ALERT
    cu1x = round(u1_rx + 7.62, 4)
    wire(u1_rx, u1_ys[0], cu1x, u1_ys[0])
    add_pwr("+3V3", round(u1_rx + 5.08, 4), u1_ys[0])
    junc(round(u1_rx + 5.08, 4), u1_ys[0])
    add_2pin_v("UAV:C", "C_U1", cu1x, round(u1_ys[0] + 5.08, 4))
    wire(u1_rx, u1_ys[1], round(u1_rx + 2.54, 4), u1_ys[1])
    add_pwr("GND", round(u1_rx + 2.54, 4), u1_ys[1])
    add_pwr("GND", cu1x, round(u1_ys[0] + 10.16, 4))
    pu1x = round(u1_rx + 15.24, 4)
    wire(u1_rx, u1_ys[2], round(pu1x + 2.54, 4), u1_ys[2])
    glabel("I2C_SDA", round(pu1x + 2.54, 4), u1_ys[2], 0)
    add_2pin_v("UAV:R", "R_PU1", pu1x, round(u1_ys[2] - 5.08, 4))
    junc(pu1x, u1_ys[2])
    add_pwr("+3V3", pu1x, round(u1_ys[2] - 10.16, 4))
    pu2x = round(u1_rx + 22.86, 4)
    wire(u1_rx, u1_ys[3], round(pu2x + 2.54, 4), u1_ys[3])
    glabel("I2C_SCL", round(pu2x + 2.54, 4), u1_ys[3], 0)
    add_2pin_v("UAV:R", "R_PU2", pu2x, round(u1_ys[3] - 5.08, 4))
    junc(pu2x, u1_ys[3])
    add_pwr("+3V3", pu2x, round(u1_ys[3] - 10.16, 4))
    nc(u1_rx, u1_ys[4])

    # ---------------- Block 4: ESC Power Distribution (J2_1..n) ----------------
    esc_comps = [c for c in design["components"] if c.ref.startswith("J2_")]
    for i, ec in enumerate(esc_comps):
        ex = g(20 + (i % 4) * 14)
        ey = g(83 + (i // 4) * 8)
        add_sym("UAV:CONN2", ec.ref, ec.value, ec.kicad_fp, ec.mpn, ex, ey, ["1", "2"])
        wire(round(ex + 7.62, 4), round(ey - 1.27, 4), round(ex + 12.70, 4), round(ey - 1.27, 4))
        add_pwr("VBAT", round(ex + 12.70, 4), round(ey - 1.27, 4))
        wire(round(ex + 7.62, 4), round(ey + 1.27, 4), round(ex + 12.70, 4), round(ey + 1.27, 4))
        add_pwr("GND", round(ex + 12.70, 4), round(ey + 1.27, 4))

    # ---------------- Block 5: J3 FC Power/I2C, J5 VTX 9V, J4 PWM ----------------
    j3x, j3y = g(95), g(84)
    add_sym("UAV:JST6", "J3", comps["J3"].value, comps["J3"].kicad_fp, comps["J3"].mpn,
            j3x, j3y, ["1", "2", "3", "4", "5", "6"])
    j3_lx = round(j3x - 8.89, 4)
    j3_ys = [round(j3y - 6.35 + i * 2.54, 4) for i in range(6)]
    wire(j3_lx, j3_ys[0], round(j3_lx - 5.08, 4), j3_ys[0])
    wire(j3_lx, j3_ys[1], round(j3_lx - 5.08, 4), j3_ys[1])
    wire(round(j3_lx - 5.08, 4), j3_ys[0], round(j3_lx - 5.08, 4), j3_ys[1])
    add_pwr("+5V", round(j3_lx - 5.08, 4), j3_ys[0])
    junc(round(j3_lx - 5.08, 4), j3_ys[0])
    wire(j3_lx, j3_ys[2], round(j3_lx - 2.54, 4), j3_ys[2])
    glabel("I2C_SCL", round(j3_lx - 2.54, 4), j3_ys[2], 180)
    wire(j3_lx, j3_ys[3], round(j3_lx - 2.54, 4), j3_ys[3])
    glabel("I2C_SDA", round(j3_lx - 2.54, 4), j3_ys[3], 180)
    wire(j3_lx, j3_ys[4], round(j3_lx - 5.08, 4), j3_ys[4])
    wire(j3_lx, j3_ys[5], round(j3_lx - 5.08, 4), j3_ys[5])
    wire(round(j3_lx - 5.08, 4), j3_ys[4], round(j3_lx - 5.08, 4), j3_ys[5])
    add_pwr("GND", round(j3_lx - 5.08, 4), j3_ys[5])
    junc(round(j3_lx - 5.08, 4), j3_ys[5])

    j5x, j5y = g(119), g(84)
    add_sym("UAV:JST4", "J5", comps["J5"].value, comps["J5"].kicad_fp, comps["J5"].mpn,
            j5x, j5y, ["1", "2", "3", "4"])
    j5_lx = round(j5x - 8.89, 4)
    j5_ys = [round(j5y - 3.81 + i * 2.54, 4) for i in range(4)]
    wire(j5_lx, j5_ys[0], round(j5_lx - 5.08, 4), j5_ys[0])
    wire(j5_lx, j5_ys[1], round(j5_lx - 5.08, 4), j5_ys[1])
    wire(round(j5_lx - 5.08, 4), j5_ys[0], round(j5_lx - 5.08, 4), j5_ys[1])
    add_pwr("+9V", round(j5_lx - 5.08, 4), j5_ys[0])
    junc(round(j5_lx - 5.08, 4), j5_ys[0])
    wire(j5_lx, j5_ys[2], round(j5_lx - 5.08, 4), j5_ys[2])
    wire(j5_lx, j5_ys[3], round(j5_lx - 5.08, 4), j5_ys[3])
    wire(round(j5_lx - 5.08, 4), j5_ys[2], round(j5_lx - 5.08, 4), j5_ys[3])
    add_pwr("GND", round(j5_lx - 5.08, 4), j5_ys[3])
    junc(round(j5_lx - 5.08, 4), j5_ys[3])

    j4c = comps["J4"]
    j4x, j4y = g(142), g(84)
    add_sym("UAV:PWM_HDR", "J4", j4c.value, j4c.kicad_fp, j4c.mpn, j4x, j4y, ["1", "2", "3"])
    j4_lx = round(j4x - 10.16, 4)
    j4_ys = [round(j4y - 2.54, 4), j4y, round(j4y + 2.54, 4)]
    wire(j4_lx, j4_ys[0], round(j4_lx - 5.08, 4), j4_ys[0])
    glabel("PWM_BUS", round(j4_lx - 5.08, 4), j4_ys[0], 180)
    wire(j4_lx, j4_ys[1], round(j4_lx - 7.62, 4), j4_ys[1])
    add_pwr("+5V", round(j4_lx - 7.62, 4), j4_ys[1])
    wire(j4_lx, j4_ys[2], round(j4_lx - 7.62, 4), j4_ys[2])
    add_pwr("GND", round(j4_lx - 7.62, 4), j4_ys[2])

    if "C_SRV" in comps:
        csx, csy = g(134), g(94)
        add_2pin_v("UAV:C", "C_SRV", csx, csy)
        add_pwr("+5V", csx, round(csy - 5.08, 4))
        add_pwr("GND", csx, round(csy + 5.08, 4))

    # Section title texts
    texts = [
        (30.0, 30.0, f"1. BATTERY INPUT ({design['connector']}), TVS PROTECTION & PARALLEL SHUNTS ({ipc.shunt.count}x {ipc.shunt.unit_mohm:.1f} mOhm)"),
        (235.0, 30.0, "2. SYNCHRONOUS BUCK REGULATORS: U2 (+5V 3A) & U3 (+9V 2A VTX)"),
        (30.0, 120.0, "3. +3.3V LOGIC LDO (U4) & INA226 KELVIN CURRENT/VOLTAGE MONITOR (U1)"),
        (30.0, 190.0, f"4. ESC POWER BUS ({design['n_motors']}x, 2 oz F.Cu+B.Cu, {ipc.busbar_width_mm:.1f} mm/layer)"),
        (225.0, 190.0, f"5. FC I2C/POWER (J3), VTX 9V (J5) & PWM HEADER (J4: {design['n_motors']}M+{design['n_servos']}S)"),
    ]
    text_sexps = [
        f'  (text {sexp_str(t)} (exclude_from_sim no) (at {tx:.2f} {ty:.2f} 0) (effects (font (size 2.0 2.0) bold) (justify left)) (uuid {sexp_str(det_uuid(f"txt:{tx}:{ty}"))}))'
        for tx, ty, t in texts
    ]

    date_str = datetime.now(timezone.utc).strftime("%Y-%m-%d")
    plat_upper = design["platform"].upper()
    cells_val = design["cells"]
    sch = (
        f'(kicad_sch (version 20231120) (generator "uav_pcb_generator") (generator_version "2.0")\n'
        f'  (uuid {sexp_str(root_uuid)})\n'
        f'  (paper "A3")\n'
        f'  (title_block\n'
        f'    (title {sexp_str(f"{name} - {plat_upper} UAV PDB")})\n'
        f'    (date {sexp_str(date_str)})\n'
        f'    (rev "2.0")\n'
        f'    (company "IHA Muhendislik Paketi")\n'
        f'    (comment 1 {sexp_str(f"{cells_val}S / Peak {ipc.peak_current_a:.0f}A / {ipc.copper_oz:.1f}oz 2-Layer / Busbar {ipc.busbar_width_mm:.1f}mm")})\n'
        f'    (comment 2 "[ANALITIK ON HESAP] IPC-2152/2221 + KiCad 8/9/10 compatible")\n'
        f'  )\n'
        f'  (lib_symbols\n' + "\n".join(lib_defs) + "\n  )\n"
        + "\n".join(text_sexps) + "\n"
        + "\n".join(junctions) + "\n"
        + "\n".join(no_connects) + "\n"
        + "\n".join(wires) + "\n"
        + "\n".join(labels) + "\n"
        + "\n".join(placed_syms) + "\n"
        + '  (sheet_instances (path "/" (page "1")))\n'
        + ')\n'
    )
    check_sexp_balance(sch, f"{name}.kicad_sch")
    out_path.write_text(sch, encoding="utf-8")


def _rounded_rect_pts(hw: float, hh: float, r: float, segs: int = 4) -> list[tuple[float, float]]:
    pts: list[tuple[float, float]] = []
    corners = [
        (hw - r, hh - r, 0.0, math.pi / 2),
        (-hw + r, hh - r, math.pi / 2, math.pi),
        (-hw + r, -hh + r, math.pi, 3 * math.pi / 2),
        (hw - r, -hh + r, 3 * math.pi / 2, 2 * math.pi),
    ]
    for cx, cy, a0, a1 in corners:
        for i in range(segs + 1):
            a = a0 + (a1 - a0) * (i / segs)
            pts.append((cx + r * math.cos(a), cy + r * math.sin(a)))
    return pts


def write_kicad_pcb(out_path: Path, design: dict[str, Any]) -> None:
    name = design["name"]
    ipc: IPC2152Result = design["ipc"]
    bw, bh = design["board_w"], design["board_h"]
    hw, hh = bw / 2.0, bh / 2.0
    ox, oy = 148.5, 105.0  # A4 landscape center (mm)

    def kx(x_b: float) -> float:
        return ox + x_b

    def ky(y_b: float) -> float:
        return oy - y_b  # board Y-up -> KiCad Y-down

    cu_thick_mm = round(ipc.copper_um * 1e-3, 4)
    core_mm = round(max(1.6 - 2.0 * cu_thick_mm, 1.0), 4)

    lines = [
        '(kicad_pcb (version 20240108) (generator "uav_pcb_generator") (generator_version "2.0")',
        '  (general (thickness 1.6) (legacy_teardrops no))',
        '  (paper "A4")',
        '  (layers',
        '    (0 "F.Cu" signal)',
        '    (31 "B.Cu" signal)',
        '    (32 "B.Adhes" user "B.Adhesive")',
        '    (33 "F.Adhes" user "F.Adhesive")',
        '    (34 "B.Paste" user)',
        '    (35 "F.Paste" user)',
        '    (36 "B.SilkS" user "B.Silkscreen")',
        '    (37 "F.SilkS" user "F.Silkscreen")',
        '    (38 "B.Mask" user)',
        '    (39 "F.Mask" user)',
        '    (44 "Edge.Cuts" user)',
        '    (46 "B.CrtYd" user "B.Courtyard")',
        '    (47 "F.CrtYd" user "F.Courtyard")',
        '    (48 "B.Fab" user)',
        '    (49 "F.Fab" user)',
        '  )',
        '  (setup',
        '    (stackup',
        '      (layer "F.SilkS" (type "Top Silk Screen"))',
        '      (layer "F.Paste" (type "Top Solder Paste"))',
        '      (layer "F.Mask" (type "Top Solder Mask") (thickness 0.01))',
        f'      (layer "F.Cu" (type "copper") (thickness {cu_thick_mm:.4f}))',
        f'      (layer "dielectric 1" (type "core") (thickness {core_mm:.4f}) (material "FR4") (epsilon_r 4.5) (loss_tangent 0.02))',
        f'      (layer "B.Cu" (type "copper") (thickness {cu_thick_mm:.4f}))',
        '      (layer "B.Mask" (type "Bottom Solder Mask") (thickness 0.01))',
        '      (layer "B.Paste" (type "Bottom Solder Paste"))',
        '      (layer "B.SilkS" (type "Bottom Silk Screen"))',
        '      (copper_finish "HASL with lead-free")',
        '    )',
        '    (pad_to_mask_clearance 0.0)',
        f'    (aux_axis_origin {ox - hw:.3f} {oy + hh:.3f})',
        f'    (grid_origin {ox - hw:.3f} {oy + hh:.3f})',
        '  )',
    ]

    # Nets
    net_map: dict[str, int] = design["net_map"]
    for net_name in design["nets"]:
        lines.append(f'  (net {net_map[net_name]} {sexp_str(net_name)})')

    # Edge.Cuts rounded outline
    outline_pts = _rounded_rect_pts(hw, hh, design["corner_r"], segs=5)
    for i in range(len(outline_pts)):
        x1, y1 = outline_pts[i]
        x2, y2 = outline_pts[(i + 1) % len(outline_pts)]
        lines.append(
            f'  (gr_line (start {kx(x1):.3f} {ky(y1):.3f}) (end {kx(x2):.3f} {ky(y2):.3f}) '
            f'(stroke (width 0.15) (type solid)) (layer "Edge.Cuts") (uuid {sexp_str(det_uuid(f"edge:{i}"))}))'
        )

    # Silkscreen title & specs
    silk_texts = [
        (0.0, hh - 2.3, f"{name} REV2.0 | {design['platform'].upper()} | {design['cells']}S {ipc.peak_current_a:.0f}A PK | {ipc.copper_oz:.0f}oz 2L", 1.15, "F.SilkS"),
        (0.0, -hh + 2.2, f"BUS:{ipc.busbar_width_mm:.1f}mm/L | VIAS:{ipc.via_count}x{ipc.via_drill_mm:.1f}mm | M3:{design['standoff_x']:.1f}x{design['standoff_y']:.1f}mm", 1.0, "F.SilkS"),
        (0.0, 0.0, f"{name} - B.Cu {ipc.copper_oz:.0f}oz (70um) BUSBAR", 1.5, "B.SilkS"),
    ]
    for sx_t, sy_t, txt, fsz, lyr in silk_texts:
        mir = " (justify mirror)" if lyr == "B.SilkS" else ""
        lines.append(
            f'  (gr_text {sexp_str(txt)} (at {kx(sx_t):.3f} {ky(sy_t):.3f} 0) (layer "{lyr}") '
            f'(uuid {sexp_str(det_uuid(f"gt:{lyr}:{txt}"))}) '
            f'(effects (font (size {fsz:.2f} {fsz:.2f}) (thickness 0.18)){mir}))'
        )

    # Footprints
    for c in design["components"]:
        cx, cy = kx(c.x), ky(c.y)
        lines.append(f'  (footprint {sexp_str(c.kicad_fp)} (layer "{c.layer}")')
        lines.append(f'    (uuid {sexp_str(det_uuid(f"fp:{name}:{c.ref}"))})')
        lines.append(f'    (at {cx:.3f} {cy:.3f} {c.rot:.1f})')
        lines.append(f'    (property "Reference" {sexp_str(c.ref)} (at 0 {-c.body_h / 2.0 - 1.1:.3f} 0) (layer "F.SilkS") (uuid {sexp_str(det_uuid(f"fr:{c.ref}"))}) (effects (font (size 0.85 0.85) (thickness 0.14))))')
        lines.append(f'    (property "Value" {sexp_str(c.value)} (at 0 {c.body_h / 2.0 + 1.1:.3f} 0) (layer "F.Fab") (uuid {sexp_str(det_uuid(f"fv:{c.ref}"))}) (effects (font (size 0.8 0.8) (thickness 0.12))))')
        lines.append(f'    (property "MPN" {sexp_str(c.mpn)} (at 0 0 0) (layer "F.Fab") (hide yes) (uuid {sexp_str(det_uuid(f"fm:{c.ref}"))}))')
        # Silkscreen & courtyard rectangle
        bw2, bh2 = c.body_w / 2.0, c.body_h / 2.0
        cw2, ch2 = bw2 + c.courtyard_pad, bh2 + c.courtyard_pad
        if not c.ref.startswith("H"):
            lines.append(f'    (fp_rect (start {-bw2:.3f} {-bh2:.3f}) (end {bw2:.3f} {bh2:.3f}) (stroke (width 0.12) (type solid)) (fill none) (layer "F.SilkS") (uuid {sexp_str(det_uuid(f"fs:{c.ref}"))}))')
            lines.append(f'    (fp_rect (start {-cw2:.3f} {-ch2:.3f}) (end {cw2:.3f} {ch2:.3f}) (stroke (width 0.05) (type solid)) (fill none) (layer "F.CrtYd") (uuid {sexp_str(det_uuid(f"fc:{c.ref}"))}))')
        else:
            lines.append(f'    (fp_circle (center 0 0) (end {bw2:.3f} 0) (stroke (width 0.15) (type solid)) (fill none) (layer "F.CrtYd") (uuid {sexp_str(det_uuid(f"fh:{c.ref}"))}))')
        if c.polarity_mark:
            pmx, pmy, pmt = c.polarity_mark
            lines.append(f'    (fp_text user {sexp_str(pmt)} (at {pmx:.3f} {-pmy:.3f} 0) (layer "F.SilkS") (uuid {sexp_str(det_uuid(f"fp_pol:{c.ref}"))}) (effects (font (size 1.0 1.0) (thickness 0.18))))')

        for idx, p in enumerate(c.pads):
            drill_str = f' (drill {p.drill:.3f})' if p.drill > 0 else ""
            rr_str = ' (roundrect_rratio 0.15)' if p.shape == "roundrect" else ""
            net_str = f' (net {net_map[p.net]} {sexp_str(p.net)})' if p.net else ""
            lines.append(
                f'    (pad {sexp_str(p.num)} {p.pad_type} {p.shape} '
                f'(at {p.x:.3f} {-p.y:.3f} {p.rot:.1f}) (size {p.w:.3f} {p.h:.3f}){drill_str} '
                f'(layers {p.layers}){rr_str}{net_str} (uuid {sexp_str(det_uuid(f"pad:{c.ref}:{idx}:{p.num}"))}))'
            )
        lines.append('  )')

    # Tracks
    for idx, t in enumerate(design["tracks"]):
        lines.append(
            f'  (segment (start {kx(t.x1):.3f} {ky(t.y1):.3f}) (end {kx(t.x2):.3f} {ky(t.y2):.3f}) '
            f'(width {t.width:.3f}) (layer "{t.layer}") (net {net_map[t.net]}) '
            f'(uuid {sexp_str(det_uuid(f"seg:{idx}:{t.net}:{t.layer}"))}))'
        )

    # Stitching Vias
    for idx, v in enumerate(design["vias"]):
        lines.append(
            f'  (via (at {kx(v.x):.3f} {ky(v.y):.3f}) (size {v.size:.3f}) (drill {v.drill:.3f}) '
            f'(layers "F.Cu" "B.Cu") (net {net_map[v.net]}) '
            f'(uuid {sexp_str(det_uuid(f"via:{idx}:{v.net}"))}))'
        )

    # Copper Zones (with explicit polygon AND filled_polygon so viewers display solid busbars immediately!)
    for idx, z in enumerate(design["zones"]):
        p_str = (
            f'(xy {kx(z.x0):.3f} {ky(z.y1):.3f}) '
            f'(xy {kx(z.x1):.3f} {ky(z.y1):.3f}) '
            f'(xy {kx(z.x1):.3f} {ky(z.y0):.3f}) '
            f'(xy {kx(z.x0):.3f} {ky(z.y0):.3f})'
        )
        lines.extend([
            f'  (zone (net {net_map[z.net]}) (net_name {sexp_str(z.net)}) (layer "{z.layer}") '
            f'(uuid {sexp_str(det_uuid(f"zn:{idx}:{z.name}"))}) (name {sexp_str(z.name)})',
            '    (hatch edge 0.5)',
            f'    (priority {z.priority})',
            f'    (connect_pads yes (clearance {z.clearance:.3f}))',
            '    (min_thickness 0.25)',
            '    (filled_areas_thickness no)',
            '    (fill yes (thermal_gap 0.4) (thermal_bridge_width 0.5))',
            f'    (polygon (pts {p_str}))',
            f'    (filled_polygon (layer "{z.layer}") (pts {p_str}))',
            '  )',
        ])

    lines.append(')')
    pcb_text = "\n".join(lines) + "\n"
    check_sexp_balance(pcb_text, f"{name}.kicad_pcb")
    out_path.write_text(pcb_text, encoding="utf-8")


# =============================================================================
# 4. KiCad-CLI Detection / Execution & DXF Fallback
# =============================================================================

def detect_kicad_cli() -> str | None:
    if TOOLING_STATUS_PATH.exists():
        try:
            data = json.loads(TOOLING_STATUS_PATH.read_text(encoding="utf-8"))
            entry = data.get("kicad-cli") or data.get("tools", {}).get("kicad-cli")
            if isinstance(entry, dict) and entry.get("installed") and entry.get("path"):
                p = Path(entry["path"])
                if p.exists():
                    return str(p)
        except Exception:
            pass
    found = shutil.which("kicad-cli")
    if found:
        return found
    for pat in [r"C:\Program Files\KiCad\*\bin\kicad-cli.exe", r"C:\Program Files (x86)\KiCad\*\bin\kicad-cli.exe"]:
        hits = sorted(glob.glob(pat), reverse=True)
        if hits:
            return hits[0]
    return None


def export_outline_dxf(out_path: Path, design: dict[str, Any]) -> None:
    if not HAS_EZDXF:
        return
    doc = ezdxf.new("R2010")
    doc.units = ezdxf.units.MM
    msp = doc.modelspace()
    layer_defs = [
        ("EDGE_CUTS", 7),
        ("MOUNT_HOLES_M3", 1),
        ("F_CU_BUSBARS", 2),
        ("B_CU_BUSBARS", 4),
        ("STITCH_VIAS", 3),
        ("PAD_CENTERS", 6),
        ("SILKSCREEN", 7),
    ]
    for lname, col in layer_defs:
        doc.layers.new(name=lname, dxfattribs={"color": col})

    hw, hh = design["board_w"] / 2.0, design["board_h"] / 2.0
    pts = _rounded_rect_pts(hw, hh, design["corner_r"], segs=6)
    msp.add_lwpolyline(pts, close=True, dxfattribs={"layer": "EDGE_CUTS"})

    for c in design["components"]:
        if c.ref.startswith("H"):
            msp.add_circle((c.x, c.y), radius=1.6, dxfattribs={"layer": "MOUNT_HOLES_M3"})
        else:
            for p in c.pads:
                msp.add_circle((c.x + p.x, c.y + p.y), radius=max(min(p.w, p.h) * 0.25, 0.25),
                               dxfattribs={"layer": "PAD_CENTERS"})
            msp.add_text(c.ref, height=1.1, dxfattribs={"layer": "SILKSCREEN"}).set_placement((c.x, c.y))

    for z in design["zones"]:
        lname = "F_CU_BUSBARS" if z.layer == "F.Cu" else "B_CU_BUSBARS"
        zpts = [(z.x0, z.y0), (z.x1, z.y0), (z.x1, z.y1), (z.x0, z.y1)]
        msp.add_lwpolyline(zpts, close=True, dxfattribs={"layer": lname})

    for v in design["vias"]:
        msp.add_circle((v.x, v.y), radius=v.drill / 2.0, dxfattribs={"layer": "STITCH_VIAS"})

    doc.saveas(str(out_path))


def run_kicad_cli_or_fallback(out_dir: Path, name: str, design: dict[str, Any]) -> tuple[dict[str, Any], dict[str, str], list[str]]:
    extra_files: dict[str, str] = {}
    warnings: list[str] = []
    sch_path = out_dir / f"{name}.kicad_sch"
    pcb_path = out_dir / f"{name}.kicad_pcb"
    cli = detect_kicad_cli()

    if not cli:
        dxf_path = out_dir / f"{name}_outline.dxf"
        if HAS_EZDXF:
            export_outline_dxf(dxf_path, design)
            extra_files["outline_dxf"] = str(dxf_path)
        summary_path = out_dir / f"{name}_gerber_ready_summary.txt"
        ipc: IPC2152Result = design["ipc"]
        summary_lines = [
            f"=== {name} Gerber-Ready Manufacturing Summary ===",
            f"Platform      : {design['platform']} ({design['cells']}S, {design['n_motors']}M + {design['n_servos']}S)",
            f"Board Size    : {design['board_w']:.2f} x {design['board_h']:.2f} mm (corner R={design['corner_r']} mm)",
            f"Mounting      : 4x M3 NPTH (3.2 mm drill) at {design['standoff_x']:.1f} x {design['standoff_y']:.1f} mm",
            f"Layers / Oz   : {ipc.layers} layers (F.Cu / B.Cu), {ipc.copper_oz:.1f} oz ({ipc.copper_um:.0f} um) FR4 1.6 mm",
            f"Surface Finish: Lead-Free HASL (or ENIG for fine-pitch VSSOP-10 INA226)",
            f"Busbar Width  : {ipc.busbar_width_mm:.2f} mm/layer ({ipc.total_equiv_width_mm:.2f} mm combined)",
            f"Stitching Vias: {ipc.via_count} vias (0.4 mm drill / 0.8 mm pad, 25 um plating)",
            f"Min Track/Clr : 0.25 mm / 0.20 mm (signal), 0.35 mm clearance (HighCurrent)",
            f"KICAD-CLI     : NOT INSTALLED -> ERC, DRC, and Gerber/Excellon drill export are PENDING.",
            f"Next Step     : Install KiCad 8/9/10 and run:",
            f"  kicad-cli sch erc --format json -o erc.json {sch_path.name}",
            f"  kicad-cli pcb drc --refill-zones --format json -o drc.json {pcb_path.name}",
            f"  kicad-cli pcb export gerbers -o gerbers/ {pcb_path.name}",
            f"  kicad-cli pcb export drill -o gerbers/ {pcb_path.name}",
            "NOTE: Never treat missing kicad-cli as DRC=0!",
        ]
        summary_path.write_text("\n".join(summary_lines) + "\n", encoding="utf-8")
        extra_files["gerber_summary"] = str(summary_path)
        warnings.append("kicad-cli not installed: ERC, DRC, and Gerber/Excellon export are PENDING (outline.dxf + summary written).")
        return {
            "installed": False,
            "path": None,
            "erc_run": False,
            "erc_status": "PENDING (kicad-cli not installed)",
            "erc_errors": None,
            "erc_warnings": None,
            "drc_run": False,
            "drc_status": "PENDING (kicad-cli not installed)",
            "drc_errors": None,
            "drc_warnings": None,
            "gerber_zip": None,
        }, extra_files, warnings

    # Real kicad-cli execution!
    erc_json = out_dir / f"{name}_erc.json"
    drc_json = out_dir / f"{name}_drc.json"
    gerber_dir = out_dir / f"{name}_gerbers"
    gerber_dir.mkdir(parents=True, exist_ok=True)
    gerber_zip = out_dir / f"{name}_gerbers.zip"

    res: dict[str, Any] = {
        "installed": True,
        "path": cli,
        "erc_run": False,
        "erc_status": "FAILED",
        "erc_errors": None,
        "erc_warnings": None,
        "drc_run": False,
        "drc_status": "FAILED",
        "drc_errors": None,
        "drc_warnings": None,
        "gerber_zip": None,
    }

    try:
        p_erc = subprocess.run(
            [cli, "sch", "erc", "--format", "json", "--output", str(erc_json), str(sch_path)],
            capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=60,
        )
        res["erc_run"] = erc_json.exists()
        if erc_json.exists():
            edata = json.loads(erc_json.read_text(encoding="utf-8"))
            viols = [v for s in edata.get("sheets", []) for v in s.get("violations", [])]
            errs = sum(1 for v in viols if v.get("severity") == "error")
            warns = sum(1 for v in viols if v.get("severity") == "warning")
            res["erc_errors"] = errs
            res["erc_warnings"] = warns
            res["erc_status"] = f"{errs} errors, {warns} warnings"
            extra_files["erc_json"] = str(erc_json)
        else:
            res["erc_status"] = f"FAILED rc={p_erc.returncode}: {p_erc.stderr.strip()[:200]}"
    except Exception as exc:
        res["erc_status"] = f"ERROR: {exc}"

    try:
        p_drc = subprocess.run(
            [cli, "pcb", "drc", "--refill-zones", "--format", "json", "--output", str(drc_json), str(pcb_path)],
            capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=90,
        )
        res["drc_run"] = drc_json.exists()
        if drc_json.exists():
            ddata = json.loads(drc_json.read_text(encoding="utf-8"))
            viols = ddata.get("violations", [])
            uncon = ddata.get("unconnected_items", [])
            errs = sum(1 for v in viols if v.get("severity") == "error")
            warns = sum(1 for v in viols if v.get("severity") == "warning")
            res["drc_errors"] = errs
            res["drc_warnings"] = warns
            res["drc_unconnected"] = len(uncon)
            res["drc_status"] = f"{errs} errors, {warns} warnings, {len(uncon)} unconnected"
            extra_files["drc_json"] = str(drc_json)
        else:
            res["drc_status"] = f"FAILED rc={p_drc.returncode}: {p_drc.stderr.strip()[:200]}"
    except Exception as exc:
        res["drc_status"] = f"ERROR: {exc}"

    try:
        p_g = subprocess.run(
            [cli, "pcb", "export", "gerbers", "--output", str(gerber_dir), str(pcb_path)],
            capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=90,
        )
        p_dr = subprocess.run(
            [cli, "pcb", "export", "drill", "--output", str(gerber_dir), str(pcb_path)],
            capture_output=True, text=True, encoding="utf-8", errors="replace", timeout=60,
        )
        gfiles = [f for f in gerber_dir.iterdir() if f.is_file()]
        if gfiles and p_g.returncode == 0 and p_dr.returncode == 0:
            with zipfile.ZipFile(gerber_zip, "w", compression=zipfile.ZIP_DEFLATED) as zf:
                for gf in gfiles:
                    zf.write(gf, arcname=gf.name)
            res["gerber_zip"] = str(gerber_zip)
            extra_files["gerber_zip"] = str(gerber_zip)
        else:
            warnings.append(f"Gerber export rc=({p_g.returncode},{p_dr.returncode})")
    except Exception as exc:
        warnings.append(f"Gerber export error: {exc}")

    return res, extra_files, warnings


# =============================================================================
# 5. BOM & CPL CSV Writers
# =============================================================================

def write_bom_csv(out_path: Path, design: dict[str, Any]) -> None:
    groups: dict[tuple[str, str, str], dict[str, Any]] = {}
    for c in design["components"]:
        if not c.bom_include:
            continue
        key = (c.value, c.package, c.mpn)
        if key not in groups:
            groups[key] = {
                "refs": [c.ref],
                "value": c.value,
                "package": c.package,
                "category": c.category,
                "mpn": c.mpn,
                "manufacturer": c.manufacturer,
                "tr1": c.tr_supplier_1,
                "tr2": c.tr_supplier_2,
                "usd": c.est_usd,
                "try": c.est_try,
                "notes": c.notes,
            }
        else:
            groups[key]["refs"].append(c.ref)

    # Use catalog live-verified USD/TRY FX rate (51.49 fallback)
    fx_try = 51.49
    cat_path = SKILL_ROOT / "data" / "uav_parts_catalog.json"
    if cat_path.exists():
        try:
            fx_try = float(json.loads(cat_path.read_text(encoding="utf-8")).get("usd_try_ref") or fx_try)
        except Exception:
            pass
    with out_path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow([
            "Ref", "Qty", "Value", "Footprint", "Category", "MPN", "Manufacturer",
            "TR_Supplier_1", "TR_Supplier_2", "Est_Unit_USD", "Est_Unit_TRY", "Notes"
        ])
        for g in sorted(groups.values(), key=lambda x: (x["category"], x["refs"][0])):
            est_try_val = round(g["usd"] * fx_try, 2) if g["usd"] > 0 else 0.0
            w.writerow([
                ",".join(g["refs"]), len(g["refs"]), g["value"], g["package"],
                g["category"], g["mpn"], g["manufacturer"], g["tr1"], g["tr2"],
                f"{g['usd']:.2f}", f"{est_try_val:.2f}", g["notes"],
            ])


def write_cpl_csv(out_path: Path, design: dict[str, Any]) -> None:
    # Origin at bottom-left corner of board outline (standard pick-and-place convention)
    hw, hh = design["board_w"] / 2.0, design["board_h"] / 2.0
    with out_path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow(["Designator", "Val", "Package", "Mid X", "Mid Y", "Rotation", "Layer"])
        for c in design["components"]:
            if not c.cpl_include:
                continue
            mid_x = c.x + hw
            mid_y = c.y + hh
            lyr = "top" if c.layer == "F.Cu" else "bottom"
            w.writerow([c.ref, c.value, c.package, f"{mid_x:.3f}", f"{mid_y:.3f}", f"{c.rot:.1f}", lyr])


# =============================================================================
# 6. Crisp Visual Renderers: Layout PNG & Schematic Diagram PNG
# =============================================================================

NET_COLOR = {
    "VBAT_IN": "#d95f02",
    "VBAT": "#e63946",
    "GND": "#2a9d8f",
    "+5V": "#f4a261",
    "+9V": "#9b5de5",
    "+3V3": "#3a86ff",
    "I2C_SDA": "#4cc9f0",
    "I2C_SCL": "#00b4d8",
    "SHUNT_P": "#ffb703",
    "SHUNT_N": "#fb8500",
}


def render_layout_png(out_path: Path, design: dict[str, Any], kicad_info: dict[str, Any]) -> None:
    ipc: IPC2152Result = design["ipc"]
    bw, bh = design["board_w"], design["board_h"]
    hw, hh = bw / 2.0, bh / 2.0
    outline_pts = _rounded_rect_pts(hw, hh, design["corner_r"], segs=8)

    fig = plt.figure(figsize=(15.8, 8.6), dpi=170, facecolor="#11161d")
    gs = fig.add_gridspec(2, 2, height_ratios=[1.0, 0.21], hspace=0.22, wspace=0.14,
                          left=0.04, right=0.96, top=0.815, bottom=0.045)
    ax_top = fig.add_subplot(gs[0, 0])
    ax_bot = fig.add_subplot(gs[0, 1])
    ax_info = fig.add_subplot(gs[1, :])

    fig.text(
        0.5, 0.945,
        f"{design['name']}  —  {design['platform'].upper()} UAV PDB  "
        f"({design['cells']}S / {ipc.peak_current_a:.0f}A Peak / {ipc.copper_oz:.1f} oz 2-Layer FR4)",
        ha="center", va="center", color="#eef4fa", fontsize=14.5, fontweight="bold",
    )
    fig.text(
        0.5, 0.903,
        f"[ANALITIK ON HESAP]  Board {bw:.1f}×{bh:.1f} mm  |  M3 Standoff {design['standoff_x']:.1f}×{design['standoff_y']:.1f} mm  |  "
        f"Busbar {ipc.busbar_width_mm:.1f} mm/layer ({ipc.total_equiv_width_mm:.1f} mm equiv)  |  "
        f"Stitching Vias: {ipc.via_count}× Ø{ipc.via_drill_mm:.1f}/{ipc.via_pad_mm:.1f} mm",
        ha="center", va="center", color="#9bb4cc", fontsize=10.0,
    )

    def draw_board_panel(ax: Any, layer: str, title: str, mirror_x: bool = False) -> None:
        ax.set_facecolor("#161d26")
        ax.set_aspect("equal")
        sx_sign = -1.0 if mirror_x else 1.0

        def tx(x: float) -> float:
            return x * sx_sign

        # PCB dark green substrate
        pts_m = [(tx(px), py) for px, py in outline_pts]
        ax.add_patch(MplPolygon(pts_m, closed=True, facecolor="#0d3b2e", edgecolor="#d4dde6", linewidth=1.6, zorder=1))

        # Zones on this layer
        zone_colors = {
            "VBAT_IN": ("#e06d1f", 0.34),
            "VBAT": ("#c93838", 0.36),
            "GND": ("#1f8f7c", 0.30),
        }
        for z in design["zones"]:
            if z.layer != layer:
                continue
            col, alp = zone_colors.get(z.net, ("#66aaff", 0.25))
            x_left = min(tx(z.x0), tx(z.x1))
            rect_w = abs(z.x1 - z.x0)
            ax.add_patch(Rectangle((x_left, z.y0), rect_w, z.y1 - z.y0,
                                   facecolor=col, alpha=alp, edgecolor=col, linewidth=1.2, zorder=2))
            # Zone label tucked into open corridor clear of H1..H4 & R1*
            zx_lbl = (z.x0 + 10.0) if z.net == "VBAT_IN" else (z.x0 + (z.x1 - z.x0) * 0.50)
            zy_lbl = (z.y1 - 2.6) if z.net == "VBAT_IN" else ((z.y0 + 4.2) if z.net == "VBAT" else (z.y0 + 2.6))
            ax.text(tx(zx_lbl), zy_lbl, z.net,
                    color="#ffffff", fontsize=7.6, fontweight="bold", alpha=0.80,
                    ha="center", va="center", zorder=3)

        # Tracks on this layer
        for t in design["tracks"]:
            if t.layer != layer:
                continue
            col = NET_COLOR.get(t.net, "#b0bec5")
            lw_pt = max(0.8, min(t.width * 1.15, 7.5))
            ax.plot([tx(t.x1), tx(t.x2)], [t.y1, t.y2], color=col, linewidth=lw_pt,
                    solid_capstyle="round", alpha=0.58, zorder=4)

        # Stitching vias (shown on both layers!)
        for v in design["vias"]:
            ax.add_patch(Circle((tx(v.x), v.y), radius=v.size / 2.0, facecolor="#e8b85b",
                                edgecolor="#5c4010", linewidth=0.35, zorder=5))
            ax.add_patch(Circle((tx(v.x), v.y), radius=v.drill / 2.0, facecolor="#0d131a",
                                edgecolor="none", zorder=6))

        # Pads (all THT/NPTH on both layers, SMD on top only)
        for c in design["components"]:
            for p in c.pads:
                if p.pad_type == "smd" and layer != "F.Cu":
                    continue
                px, py = tx(c.x + p.x), c.y + p.y
                if p.pad_type == "np_thru_hole":
                    ax.add_patch(Circle((px, py), radius=3.0, facecolor="none", edgecolor="#f0c869",
                                        linestyle="--", linewidth=0.8, zorder=7))
                    ax.add_patch(Circle((px, py), radius=p.drill / 2.0, facecolor="#0b0f14",
                                        edgecolor="#d7e1ea", linewidth=0.9, zorder=8))
                else:
                    col = "#f2c14e" if p.pad_type in ("smd", "thru_hole") else "#90a4ae"
                    if p.shape in ("circle", "oval"):
                        ax.add_patch(Circle((px, py), radius=p.w / 2.0, facecolor=col,
                                            edgecolor="#523f10", linewidth=0.45, zorder=7))
                    else:
                        ax.add_patch(Rectangle((px - p.w / 2.0, py - p.h / 2.0), p.w, p.h,
                                               facecolor=col, edgecolor="#523f10", linewidth=0.45, zorder=7))
                    if p.drill > 0:
                        ax.add_patch(Circle((px, py), radius=p.drill / 2.0, facecolor="#101820",
                                            edgecolor="none", zorder=8))

        # Silkscreen component outlines & refs on Top
        if layer == "F.Cu":
            ax.axhline(0.0, xmin=0.08, xmax=0.92, color="#dce6f0", linestyle="--", linewidth=0.55, alpha=0.45, zorder=3)
            for c in design["components"]:
                if c.ref.startswith("H"):
                    hx_off = -3.8 if c.x < 0 else 3.8
                    hy_off = 3.2 if c.y > 0 else -3.2
                    ax.text(tx(c.x + hx_off), c.y + hy_off, c.ref, color="#ffd166", fontsize=5.8,
                            fontweight="bold", ha="center", va="center", zorder=10)
                    continue
                ax.add_patch(Rectangle((tx(c.x) - c.body_w / 2.0, c.y - c.body_h / 2.0), c.body_w, c.body_h,
                                       facecolor="none", edgecolor="#f4f7fa", linewidth=0.72, alpha=0.84, zorder=9))
                lbl = c.silk_label or c.ref
                if lbl:
                    # Stagger label above or below for dense rows to avoid any collision
                    below = c.ref in ("D1", "C5", "C7", "C9", "C11", "R_LED1", "R_LED2", "R_LED3", "C13", "C14", "C_U1", "R_PU2", "R_S2", "C4")
                    ly = (c.y - c.body_h / 2.0 - 0.65) if below else (c.y + c.body_h / 2.0 + 0.55)
                    va = "top" if below else "bottom"
                    fsize = 5.6 if len(lbl) <= 4 else 4.9
                    ax.text(tx(c.x), ly, lbl, color="#ffffff",
                            fontsize=fsize, ha="center", va=va, fontweight="bold", zorder=10)
                if c.polarity_mark:
                    pmx, pmy, pmt = c.polarity_mark
                    ax.text(tx(c.x + pmx), c.y + pmy, pmt, color="#ffeb3b", fontsize=6.8,
                            fontweight="bold", ha="center", va="center", zorder=10)
        else:
            ax.text(0, hh - 8.2, f"B.Cu ({ipc.copper_oz:.1f} oz / {ipc.copper_um:.0f} um) — Mirrored Top-Down\n"
                                 f"Stitched Vias: VBAT_IN={design['via_counts_by_net']['VBAT_IN']} | "
                                 f"VBAT={design['via_counts_by_net']['VBAT']} | "
                                 f"GND={design['via_counts_by_net']['GND']}",
                    color="#d9e8f5", fontsize=7.4, ha="center", va="center",
                    bbox=dict(boxstyle="round,pad=0.38", facecolor="#0d2230", edgecolor="#5682a3", alpha=0.92), zorder=10)

        # Dimensional callouts
        dim_y = -hh - 4.2
        ax.annotate("", xy=(-hw, dim_y), xytext=(hw, dim_y),
                    arrowprops=dict(arrowstyle="<->", color="#8ab4f8", lw=1.1))
        ax.text(0, dim_y - 1.2, f"{bw:.1f} mm", color="#8ab4f8", fontsize=8.5, ha="center", va="top", fontweight="bold")
        dim_x = hw + 4.2
        ax.annotate("", xy=(dim_x, -hh), xytext=(dim_x, hh),
                    arrowprops=dict(arrowstyle="<->", color="#8ab4f8", lw=1.1))
        ax.text(dim_x + 1.1, 0, f"{bh:.1f} mm", color="#8ab4f8", fontsize=8.5, ha="left", va="center", rotation=90, fontweight="bold")

        # Standoff dimension lines on top view
        if layer == "F.Cu":
            hx, hy = design["standoff_x"] / 2.0, design["standoff_y"] / 2.0
            ax.plot([-hx, hx], [hy, hy], color="#ffd166", linestyle=":", linewidth=0.75, alpha=0.55, zorder=2)
            ax.plot([hx, hx], [-hy, hy], color="#ffd166", linestyle=":", linewidth=0.75, alpha=0.55, zorder=2)

        ax.set_title(title, color="#eef4fa", fontsize=11.0, fontweight="bold", pad=8)
        ax.set_xlim(-hw - 7.5, hw + 9.0)
        ax.set_ylim(-hh - 8.5, hh + 6.5)
        ax.tick_params(colors="#6c7a89", labelsize=7.5)
        for sp in ax.spines.values():
            sp.set_color("#2e3b48")

    draw_board_panel(ax_top, "F.Cu", "Top Layer — F.Cu + Silkscreen + Components", mirror_x=False)
    draw_board_panel(ax_bot, "B.Cu", "Bottom Layer — B.Cu Busbar + Stitching Vias (Mirrored)", mirror_x=True)

    # Bottom KPI bar
    ax_info.set_facecolor("#18212b")
    ax_info.set_xticks([])
    ax_info.set_yticks([])
    for sp in ax_info.spines.values():
        sp.set_color("#2e3b48")
    if kicad_info["installed"]:
        ee = kicad_info.get("erc_errors")
        de = kicad_info.get("drc_errors")
        du = kicad_info.get("drc_unconnected")
        kc_txt = f"ERC:{ee}e  DRC:{de}e\nUnconn: {du}"
        kc_err = (ee is not None and ee > 0) or (de is not None and de > 0)
    else:
        kc_txt = "PENDING\n(not installed)"
        kc_err = False
    kpis = [
        ("IPC-2152 Busbar", f"{ipc.busbar_width_mm:.1f} mm/layer\n({ipc.total_equiv_width_mm:.1f} mm 2L eq)"),
        ("Copper & Loss", f"{ipc.copper_oz:.1f} oz ({ipc.copper_um:.0f} um)\n{ipc.copper_loss_w:.2f} W pk | {ipc.copper_loss_cont_w:.2f} W cont"),
        ("Voltage Drop", f"{ipc.voltage_drop_v:.3f} V ({ipc.voltage_drop_pct:.2f}%)\nR_bus={ipc.r_bus_roundtrip_mohm:.3f} mOhm"),
        ("Temp Rise ΔT", f"IPC-2152: {ipc.delta_t_c:.1f} °C\nConv cont: {ipc.delta_t_conv_cont_c:.1f} °C"),
        ("Shunt (INA226)", f"{ipc.shunt.count}×{ipc.shunt.unit_mohm:.1f} mOhm\n{ipc.shunt.eff_mohm:.3f} mOhm | {ipc.shunt.peak_mv:.1f} mV"),
        ("Stitching Vias", f"{ipc.via_count}× Ø{ipc.via_drill_mm:.1f}/{ipc.via_pad_mm:.1f}\nR_arr={ipc.via_array_resistance_mohm:.3f} mOhm"),
        ("kicad-cli Gate", kc_txt),
    ]
    n_k = len(kpis)
    for i, (k, v) in enumerate(kpis):
        x0 = i / n_k + 0.008
        w_b = 1.0 / n_k - 0.016
        ax_info.add_patch(FancyBboxPatch((x0, 0.14), w_b, 0.72, boxstyle="round,pad=0.01,rounding_size=0.02",
                                         transform=ax_info.transAxes, facecolor="#1f2a37", edgecolor="#38495c", linewidth=0.9))
        ax_info.text(x0 + w_b / 2.0, 0.68, k, transform=ax_info.transAxes, ha="center", va="center",
                     color="#8ab4f8", fontsize=8.0, fontweight="bold")
        if k == "kicad-cli Gate":
            vcol = "#f5b041" if "PENDING" in v else ("#f87171" if kc_err else "#4ade80")
        else:
            vcol = "#eef4fa"
        ax_info.text(x0 + w_b / 2.0, 0.35, v, transform=ax_info.transAxes, ha="center", va="center",
                     color=vcol, fontsize=7.2, fontweight="bold")

    plt.savefig(out_path, dpi=170, facecolor=fig.get_facecolor())
    plt.close(fig)


def render_schematic_diagram_png(out_path: Path, design: dict[str, Any], kicad_info: dict[str, Any]) -> None:
    ipc: IPC2152Result = design["ipc"]
    fig, ax = plt.subplots(figsize=(16.0, 9.6), dpi=165, facecolor="#f7f9fc")
    ax.set_facecolor("#ffffff")
    ax.set_xlim(0, 100)
    ax.set_ylim(0, 62)
    ax.set_aspect("equal")
    ax.set_xticks([])
    ax.set_yticks([])

    # Outer engineering frame & faint blueprint grid
    ax.grid(True, color="#e6edf5", linewidth=0.4, zorder=0)
    ax.add_patch(Rectangle((1.2, 1.2), 97.6, 59.6, fill=False, edgecolor="#1c3552", linewidth=1.8, zorder=1))
    ax.add_patch(Rectangle((2.0, 2.0), 96.0, 58.0, fill=False, edgecolor="#1c3552", linewidth=0.7, zorder=1))

    def box(x: float, y: float, w: float, h: float, title: str, subtitle: str,
            fc: str = "#f0f5fa", ec: str = "#1e4e79", lw: float = 1.3, title_c: str = "#0f2c47") -> None:
        ax.add_patch(FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.15,rounding_size=0.4",
                                    facecolor=fc, edgecolor=ec, linewidth=lw, zorder=3))
        ax.text(x + w / 2.0, y + h * 0.63, title, ha="center", va="center", fontsize=8.3,
                fontweight="bold", color=title_c, zorder=4)
        ax.text(x + w / 2.0, y + h * 0.30, subtitle, ha="center", va="center", fontsize=6.6,
                color="#334e68", zorder=4)

    def wire(pts: list[tuple[float, float]], color: str = "#1c3552", lw: float = 1.5, ls: str = "-") -> None:
        xs, ys = zip(*pts)
        ax.plot(xs, ys, color=color, linewidth=lw, linestyle=ls, solid_capstyle="round", zorder=2)

    def dot(x: float, y: float, color: str = "#1c3552") -> None:
        ax.add_patch(Circle((x, y), radius=0.35, facecolor=color, edgecolor="none", zorder=5))

    def label(x: float, y: float, text: str, color: str = "#1c3552", size: float = 6.9, ha: str = "center") -> None:
        ax.text(x, y, text, color=color, fontsize=size, fontweight="bold", ha=ha, va="center",
                bbox=dict(boxstyle="square,pad=0.12", facecolor="#ffffff", edgecolor="none", alpha=0.85), zorder=6)

    # Sheet header band
    ax.text(3.5, 57.6, f"{design['name']}  —  ELECTRICAL SCHEMATIC OVERVIEW (KiCad .kicad_sch paired)",
            fontsize=12.5, fontweight="bold", color="#0f2c47", va="center")
    ax.text(3.5, 55.2, f"Platform: {design['platform'].upper()}  |  {design['cells']}S ({ipc.voltage_v:.1f}V nom)  |  "
                       f"Peak {ipc.peak_current_a:.0f}A / Cont {ipc.cont_current_a:.0f}A  |  2-Layer {ipc.copper_oz:.1f} oz ({ipc.copper_um:.0f} um) FR4",
            fontsize=8.2, color="#486581", va="center")

    # Section zone frames
    sections = [
        (3.2, 30.0, 56.0, 23.0, "1. POWER ENTRY, PROTECTION & KELVIN SHUNT"),
        (60.8, 30.0, 36.0, 23.0, "2. DUAL SYNCHRONOUS BUCK REGULATORS"),
        (3.2, 6.0, 35.0, 22.0, "3. 3.3V LDO & INA226 I2C TELEMETRY"),
        (39.8, 12.0, 57.0, 16.0, "4. ESC POWER DISTRIBUTION & AVIONICS / PWM HEADERS"),
    ]
    for sx, sy, sw, sh, stitle in sections:
        ax.add_patch(Rectangle((sx, sy), sw, sh, fill=False, edgecolor="#9fb3c8",
                               linestyle="--", linewidth=0.9, zorder=1))
        ax.text(sx + 0.9, sy + sh - 1.3, stitle, fontsize=7.0, fontweight="bold", color="#334e68", va="center")

    # ---------------- Section 1: Power Entry, TVS, Bulk Caps, Shunt ----------------
    box(5.0, 39.5, 9.5, 8.2, f"J1 {design['connector']}", f"{ipc.main_wire_awg} AWG\n+ / - Input", "#fff4e6", "#d95f02")
    # VBAT_IN rail
    wire([(14.5, 45.8), (37.0, 45.8)], "#d95f02", 2.4)
    label(25.5, 47.4, "VBAT_IN (PWR_FLAG)", "#d95f02", 6.8)
    # GND rail
    wire([(14.5, 41.2), (57.5, 41.2)], "#1f7a6c", 2.4)
    label(18.0, 39.6, "GND (PWR_FLAG)", "#1f7a6c", 6.4)
    # D1 TVS
    tvs_val = "SMBJ24A" if design["cells"] <= 4 else ("SMBJ36A" if design["cells"] <= 6 else "SMBJ48A")
    box(17.2, 33.2, 6.2, 4.4, "D1 TVS", tvs_val, "#fde8e8", "#c0392b")
    wire([(20.3, 45.8), (20.3, 37.6)], "#d95f02", 1.3); dot(20.3, 45.8, "#d95f02")
    wire([(20.3, 33.2), (20.3, 31.8), (26.5, 31.8), (26.5, 41.2)], "#1f7a6c", 1.2); dot(26.5, 41.2, "#1f7a6c")
    # C1 / C2 Bulk Caps
    c_lbl = "1000uF 35V\nLow-ESR" if design["cells"] <= 6 else "1000uF 50V\nLow-ESR"
    box(25.0, 33.2, 6.8, 4.4, "C1 Bulk", c_lbl, "#e8f4f8", "#1c6e8c")
    wire([(28.4, 45.8), (28.4, 37.6)], "#d95f02", 1.3); dot(28.4, 45.8, "#d95f02")
    wire([(28.4, 41.2), (28.4, 37.6)], "#1f7a6c", 1.2); dot(28.4, 41.2, "#1f7a6c")
    if ipc.peak_current_a >= 75.0:
        box(32.5, 33.2, 5.2, 4.4, "C2 Bulk", "470uF\nLow-ESR", "#e8f4f8", "#1c6e8c")
        wire([(35.1, 45.8), (35.1, 37.6)], "#d95f02", 1.2); dot(35.1, 45.8, "#d95f02")
        wire([(35.1, 41.2), (35.1, 37.6)], "#1f7a6c", 1.1); dot(35.1, 41.2, "#1f7a6c")

    # Shunt bank
    sh_sub = f"{ipc.shunt.count}×{ipc.shunt.unit_mohm:.1f}mΩ (3W)\nR_eff={ipc.shunt.eff_mohm:.3f}mΩ"
    box(37.0, 42.6, 10.6, 6.4, "R1* Shunt", sh_sub, "#fff8e1", "#c27803", lw=1.6)
    # VBAT rail
    wire([(47.6, 45.8), (58.0, 45.8)], "#c92a2a", 2.6)
    label(52.8, 47.4, "VBAT", "#c92a2a", 7.2)
    # C3, C4 HF bypass + D4 LED
    box(49.2, 33.2, 4.5, 4.4, "C3/C4", "10uF+\n100nF", "#e8f4f8", "#1c6e8c")
    wire([(51.4, 45.8), (51.4, 37.6)], "#c92a2a", 1.2); dot(51.4, 45.8, "#c92a2a")
    wire([(51.4, 41.2), (51.4, 37.6)], "#1f7a6c", 1.2); dot(51.4, 41.2, "#1f7a6c")
    box(54.4, 33.2, 3.9, 4.4, "D4", "VBAT\nLED", "#fde8e8", "#b02a37")
    wire([(56.3, 45.8), (56.3, 37.6)], "#c92a2a", 1.0); dot(56.3, 45.8, "#c92a2a")
    wire([(56.3, 41.2), (56.3, 37.6)], "#1f7a6c", 1.0); dot(56.3, 41.2, "#1f7a6c")

    # ---------------- Section 2: Dual Buck Regulators ----------------
    wire([(58.0, 45.8), (62.8, 45.8)], "#c92a2a", 2.0)
    wire([(62.8, 45.8), (62.8, 35.6), (65.0, 35.6)], "#c92a2a", 1.8)
    dot(62.8, 45.8, "#c92a2a")
    # U2 5V 3A
    box(65.0, 42.4, 12.2, 6.8, "U2 LMR33630", "3.8-36V → +5V 3A\nC5/C6/R_FB1-2/R_EN1", "#eef2ff", "#364fc7")
    box(79.6, 43.2, 6.2, 5.2, "L1", "10uH\n4.5A", "#f3f0ff", "#5f3dc4")
    wire([(77.2, 45.8), (79.6, 45.8)], "#364fc7", 1.5)
    wire([(85.8, 45.8), (94.8, 45.8)], "#d97706", 2.0)
    wire([(91.0, 45.8), (91.0, 45.0)], "#d97706", 1.2); dot(91.0, 45.8, "#d97706")
    box(87.2, 42.0, 7.6, 3.0, "C7/C8 + D2", "2×22uF | GRN", "#fff4e6", "#d97706")
    label(92.5, 47.4, "+5V (3A)", "#d97706", 7.0)
    # U3 9V 2A
    box(65.0, 32.2, 12.2, 6.8, "U3 LMR33620", "3.8-36V → +9V 2A\nC9/C10/R_FB3-4/R_EN2", "#f3f0ff", "#6741d9")
    box(79.6, 33.0, 6.2, 5.2, "L2", "15uH\n3.5A", "#f3f0ff", "#5f3dc4")
    wire([(77.2, 35.6), (79.6, 35.6)], "#6741d9", 1.5)
    wire([(85.8, 35.6), (94.8, 35.6)], "#7c3aed", 2.0)
    wire([(91.0, 35.6), (91.0, 34.8)], "#7c3aed", 1.2); dot(91.0, 35.6, "#7c3aed")
    box(87.2, 31.8, 7.6, 3.0, "C11/C12 + D3", "2×22uF | AMB", "#f5f3ff", "#7c3aed")
    label(92.5, 37.2, "+9V (2A)", "#7c3aed", 7.0)

    # ---------------- Section 3: LDO + INA226 ----------------
    box(5.2, 14.5, 8.8, 7.2, "U4 AP2112K", "+5V → +3.3V\nC13 / C14 1uF", "#e7f5ff", "#1864ab")
    wire([(5.2, 19.6), (3.8, 19.6)], "#d97706", 1.5); label(4.3, 21.1, "+5V", "#d97706", 6.0)
    wire([(14.0, 19.6), (20.8, 19.6)], "#1971c2", 1.5); label(16.6, 21.1, "+3V3", "#1971c2", 6.2)
    box(20.8, 12.2, 14.5, 11.2, "U1 INA226", "16-bit I2C Monitor\nAddr 0x40 | VS=3.3V\nC_U1 100nF", "#e3fafc", "#0c8599", lw=1.6)
    # Kelvin taps from R1* (routed cleanly right of U4!)
    wire([(38.8, 42.6), (38.8, 26.8), (18.4, 26.8), (18.4, 17.8), (20.8, 17.8)], "#d95f02", 1.1, "--")
    label(29.0, 26.8, "SHUNT+ (R_S1 10Ω)", "#d95f02", 5.8)
    wire([(45.8, 42.6), (45.8, 24.8), (19.5, 24.8), (19.5, 15.0), (20.8, 15.0)], "#c92a2a", 1.1, "--")
    label(31.5, 24.8, "SHUNT- (R_S2 10Ω)", "#c92a2a", 5.8)
    # Pull-ups
    box(21.5, 7.2, 13.0, 3.6, "R_PU1 / R_PU2", "4.7kΩ to +3V3 (SDA / SCL)", "#e7f5ff", "#1864ab")
    wire([(28.0, 12.2), (28.0, 10.8)], "#0c8599", 1.1)
    # I2C bus to J3
    wire([(35.3, 17.5), (56.0, 17.5)], "#0b7285", 1.4)
    label(45.5, 18.9, "I2C SDA / SCL (3.3V)", "#0b7285", 6.2)

    # ---------------- Section 4: ESC Bus + J3 + J5 + J4 ----------------
    esc_txt = f"{design['n_motors']}× ESC +/- Pads\n{ipc.esc_wire_awg} AWG | {ipc.busbar_width_mm:.1f}mm/L"
    box(42.0, 20.5, 14.5, 5.2, "J2_1..n ESC BUS", esc_txt, "#fde8e8", "#c92a2a", lw=1.6)
    wire([(49.2, 45.8), (49.2, 25.7)], "#c92a2a", 2.0, "-")
    dot(49.2, 45.8, "#c92a2a")

    box(58.5, 14.5, 12.2, 10.8, "J3 FC_PWR_I2C", "JST-GH 6P\n1-2: +5V | 3: SCL\n4: SDA | 5-6: GND", "#fff4e6", "#d97706")
    wire([(64.6, 25.3), (64.6, 26.8)], "#d97706", 1.4); label(64.6, 27.6, "+5V / GND", "#d97706", 5.6)
    box(72.5, 14.5, 10.5, 10.8, "J5 VTX_9V", "JST-GH 4P\n1-2: +9V\n3-4: GND", "#f3f0ff", "#7c3aed")
    wire([(77.7, 25.3), (77.7, 26.8)], "#7c3aed", 1.4); label(77.7, 27.6, "+9V / GND", "#7c3aed", 5.6)
    box(84.6, 14.5, 10.8, 10.8, "J4 PWM BANK", f"2.54mm 3-Pin\n{design['n_motors']}M + {design['n_servos']}S\nS / +5V / GND", "#ebfbee", "#2b8a3e")
    wire([(90.0, 25.3), (90.0, 26.8)], "#2b8a3e", 1.4); label(90.0, 27.6, "+5V / PWM", "#2b8a3e", 5.6)
    wire([(56.0, 17.5), (58.5, 17.5)], "#0b7285", 1.4)

    # Title Block (bottom-right IEEE/ISO style)
    tb_x, tb_y, tb_w, tb_h = 40.0, 2.8, 57.2, 7.6
    ax.add_patch(Rectangle((tb_x, tb_y), tb_w, tb_h, facecolor="#f1f5f9", edgecolor="#1c3552", linewidth=1.2, zorder=4))
    ax.plot([tb_x + 30.0, tb_x + 30.0], [tb_y, tb_y + tb_h], color="#1c3552", linewidth=0.9, zorder=5)
    ax.plot([tb_x, tb_x + tb_w], [tb_y + 3.8, tb_y + 3.8], color="#1c3552", linewidth=0.9, zorder=5)
    ax.text(tb_x + 1.2, tb_y + 5.7, f"PROJECT: {design['name']}  ({design['platform'].upper()})", fontsize=7.6, fontweight="bold", color="#0f2c47", va="center", zorder=5)
    ax.text(tb_x + 1.2, tb_y + 1.9, f"BOARD: {design['board_w']:.1f}×{design['board_h']:.1f}mm | M3 {design['standoff_x']:.1f}×{design['standoff_y']:.1f}mm | 2L {ipc.copper_oz:.1f}oz", fontsize=6.5, color="#334e68", va="center", zorder=5)
    ax.text(tb_x + 31.2, tb_y + 5.7, f"IPC-2152: {ipc.busbar_width_mm:.1f}mm/L | ΔT={ipc.delta_t_c:.1f}°C | {ipc.via_count} vias", fontsize=6.5, fontweight="bold", color="#0c5460", va="center", zorder=5)
    if kicad_info["installed"]:
        ee = kicad_info.get("erc_errors")
        de = kicad_info.get("drc_errors")
        du = kicad_info.get("drc_unconnected")
        k_txt = f"ERC:{ee}e | DRC:{de}e | U:{du}u"
        k_col = "#b91c1c" if ((ee or 0) > 0 or (de or 0) > 0) else "#0f5132"
    else:
        k_txt = "kicad-cli: PENDING"
        k_col = "#b45309"
    ax.text(tb_x + 31.2, tb_y + 1.9, f"[ANALITIK ON HESAP] | {k_txt}", fontsize=6.1, color=k_col, fontweight="bold", va="center", zorder=5)

    # Bottom-left note (wrapped neatly inside x=3.2..38.0 so it never touches Title Block)
    ax.text(3.2, 4.1, "NOTE: Component values, nets & refs match\n<name>.kicad_sch / .kicad_pcb / _BOM.csv 1:1.",
            fontsize=6.2, color="#486581", va="center")

    plt.tight_layout(pad=0.3)
    plt.savefig(out_path, dpi=165, facecolor=fig.get_facecolor())
    plt.close(fig)


# =============================================================================
# 7. CLI & Main Entrypoint
# =============================================================================

PLATFORM_DEFAULTS = {
    "fixed_wing": {"cells": 4, "peak_current_a": 45.0, "n_motors": 1, "n_servos": 4},
    "multirotor": {"cells": 6, "peak_current_a": 120.0, "n_motors": 4, "n_servos": 0},
    "vtol":       {"cells": 6, "peak_current_a": 80.0, "n_motors": 5, "n_servos": 4},
}


def load_spec_json(path: Path | None) -> dict[str, Any]:
    if not path or not path.exists():
        return {}
    return json.loads(path.read_text(encoding="utf-8-sig"))


def main() -> None:
    ap = argparse.ArgumentParser(description="[ANALITIK ON HESAP] Parametric UAV PDB / Carrier PCB Generator (KiCad 8/9/10)")
    ap.add_argument("--platform", choices=["fixed_wing", "multirotor", "vtol"], default=None)
    ap.add_argument("--out-dir", type=Path, required=True)
    ap.add_argument("--name", type=str, default=None)
    ap.add_argument("--cells", type=int, default=None)
    ap.add_argument("--peak-current-a", type=float, default=None)
    ap.add_argument("--cont-current-a", type=float, default=None)
    ap.add_argument("--n-motors", type=int, default=None)
    ap.add_argument("--n-servos", type=int, default=None)
    ap.add_argument("--connector", choices=["XT60", "XT90"], default=None)
    ap.add_argument("--board-mm", type=str, default=None, help="WxH in mm (optional)")
    ap.add_argument("--standoff-mm", type=str, default=None, help="WxH M3 pattern in mm (default 30.5x30.5)")
    ap.add_argument("--copper-oz", type=float, default=2.0)
    ap.add_argument("--max-dt-c", type=float, default=20.0)
    ap.add_argument("--spec-json", type=Path, default=None)
    args = ap.parse_args()

    spec = load_spec_json(args.spec_json)
    platform = args.platform or spec.get("platform") or spec.get("mode") or "fixed_wing"
    if platform not in PLATFORM_DEFAULTS:
        platform = "fixed_wing"
    pdef = PLATFORM_DEFAULTS[platform]

    name = args.name or spec.get("name") or f"KARTAL_PDB_{platform.upper()}"
    cells = args.cells if args.cells is not None else int(spec.get("cells") or pdef["cells"])
    peak_a = args.peak_current_a if args.peak_current_a is not None else float(spec.get("peak_current_a") or pdef["peak_current_a"])
    cont_a = args.cont_current_a if args.cont_current_a is not None else float(spec.get("cont_current_a") or round(peak_a * 0.62, 1))
    n_motors = args.n_motors if args.n_motors is not None else int(spec.get("n_motors") or pdef["n_motors"])
    n_servos = args.n_servos if args.n_servos is not None else int(spec.get("n_servos") if spec.get("n_servos") is not None else pdef["n_servos"])
    connector = args.connector or spec.get("connector") or ("XT90" if peak_a > 65.0 else "XT60")
    board_mm_override = parse_pair(args.board_mm, "--board-mm") if args.board_mm else (
        parse_pair(spec["board_mm"], "spec.board_mm") if spec.get("board_mm") else None
    )
    standoff_str = args.standoff_mm or spec.get("standoff_mm") or "30.5x30.5"
    standoff_mm = parse_pair(standoff_str, "--standoff-mm")

    out_dir: Path = args.out_dir
    out_dir.mkdir(parents=True, exist_ok=True)

    # Estimate busbar length from board width (rough ~44% of span)
    est_bus_len_mm = 42.0 if peak_a < 70 else (48.0 if peak_a < 105 else 54.0)
    ipc, warn_ipc = calc_ipc2152(
        peak_current_a=peak_a,
        cont_current_a=cont_a,
        cells=cells,
        n_motors=n_motors,
        copper_oz=args.copper_oz,
        max_dt_c=args.max_dt_c,
        busbar_length_mm=est_bus_len_mm,
    )
    if spec.get("main_wire_awg"):
        try:
            ipc.main_wire_awg = min(ipc.main_wire_awg, int(spec["main_wire_awg"]))
        except (TypeError, ValueError):
            pass

    design = build_board_design(
        name=name,
        platform=platform,
        cells=cells,
        n_motors=n_motors,
        n_servos=n_servos,
        connector=connector,
        ipc=ipc,
        board_mm_override=board_mm_override,
        standoff_mm=standoff_mm,
    )

    # Output paths
    pro_path = out_dir / f"{name}.kicad_pro"
    sch_path = out_dir / f"{name}.kicad_sch"
    pcb_path = out_dir / f"{name}.kicad_pcb"
    bom_path = out_dir / f"{name}_BOM.csv"
    cpl_path = out_dir / f"{name}_CPL.csv"
    layout_png = out_dir / f"{name}_layout.png"
    sch_png = out_dir / f"{name}_schematic_diagram.png"
    report_path = out_dir / "pcb_report.json"

    write_kicad_pro(pro_path, design)
    write_kicad_sch(sch_path, design)
    write_kicad_pcb(pcb_path, design)
    write_bom_csv(bom_path, design)
    write_cpl_csv(cpl_path, design)

    kicad_info, extra_files, warn_cli = run_kicad_cli_or_fallback(out_dir, name, design)
    render_layout_png(layout_png, design, kicad_info)
    render_schematic_diagram_png(sch_png, design, kicad_info)

    all_warnings = warn_ipc + design["warnings"] + warn_cli
    files_map = {
        "kicad_pro": str(pro_path),
        "kicad_sch": str(sch_path),
        "kicad_pcb": str(pcb_path),
        "bom_csv": str(bom_path),
        "cpl_csv": str(cpl_path),
        "layout_png": str(layout_png),
        "schematic_png": str(sch_png),
        "report_json": str(report_path),
        **extra_files,
    }

    report = {
        "name": name,
        "platform": platform,
        "tag": "[ANALITIK ON HESAP]",
        "board": {
            "width_mm": design["board_w"],
            "height_mm": design["board_h"],
            "standoff_mm": [design["standoff_x"], design["standoff_y"]],
            "connector": connector,
            "cells": cells,
            "n_motors": n_motors,
            "n_servos": n_servos,
        },
        "ipc2152": {
            "busbar_width_mm": ipc.busbar_width_mm,
            "busbar_width_ipc2221_per_layer_mm": ipc.busbar_width_ipc2221_per_layer_mm,
            "total_equiv_width_mm": ipc.total_equiv_width_mm,
            "busbar_length_mm": ipc.busbar_length_mm,
            "copper_oz": ipc.copper_oz,
            "copper_um": ipc.copper_um,
            "layers": ipc.layers,
            "via_count": ipc.via_count,
            "via_count_per_rail": ipc.via_count_per_rail,
            "via_drill_mm": ipc.via_drill_mm,
            "via_pad_mm": ipc.via_pad_mm,
            "via_ampacity_a": ipc.via_ampacity_a,
            "via_array_resistance_mohm": ipc.via_array_resistance_mohm,
            "r_bus_roundtrip_mohm": ipc.r_bus_roundtrip_mohm,
            "copper_loss_w": ipc.copper_loss_w,
            "copper_loss_cont_w": ipc.copper_loss_cont_w,
            "voltage_drop_v": ipc.voltage_drop_v,
            "voltage_drop_pct": ipc.voltage_drop_pct,
            "voltage_drop_cont_v": ipc.voltage_drop_cont_v,
            "voltage_drop_cont_pct": ipc.voltage_drop_cont_pct,
            "delta_t_c": ipc.delta_t_c,
            "delta_t_conv_cont_c": ipc.delta_t_conv_cont_c,
            "delta_t_conv_peak_c": ipc.delta_t_conv_peak_c,
            "shunt_count": ipc.shunt.count,
            "shunt_unit_mohm": ipc.shunt.unit_mohm,
            "shunt_eff_mohm": ipc.shunt.eff_mohm,
            "shunt_peak_mv": ipc.shunt.peak_mv,
            "shunt_loss_peak_w": ipc.shunt.peak_loss_w,
            "shunt_mpn": ipc.shunt.mpn,
            "total_loss_w": ipc.total_loss_w,
            "peak_current_a": ipc.peak_current_a,
            "cont_current_a": ipc.cont_current_a,
            "voltage_v": ipc.voltage_v,
            "main_wire_awg": ipc.main_wire_awg,
            "esc_wire_awg": ipc.esc_wire_awg,
        },
        "kicad_cli": kicad_info,
        "components_count": len(design["components"]),
        "nets_count": len([n for n in design["nets"] if n]),
        "via_counts_by_net": design["via_counts_by_net"],
        "files": files_map,
        "status": "OK",
        "warnings": all_warnings,
    }
    report_path.write_text(json.dumps(report, indent=2), encoding="utf-8")

    print(f"[OK] {name} ({platform}) -> {out_dir}")
    print(f"  Board     : {design['board_w']:.1f} x {design['board_h']:.1f} mm | M3 standoff {design['standoff_x']:.1f}x{design['standoff_y']:.1f} mm | {connector}")
    print(f"  IPC-2152  : {ipc.busbar_width_mm:.1f} mm/layer x {ipc.layers}L ({ipc.copper_oz:.1f} oz / {ipc.copper_um:.0f} um) | dT={ipc.delta_t_c:.1f} C")
    print(f"  Loss/Drop : {ipc.copper_loss_w:.2f} W pk ({ipc.copper_loss_cont_w:.2f} W cont) | {ipc.voltage_drop_v:.3f} V ({ipc.voltage_drop_pct:.2f}%)")
    print(f"  Shunt/Vias: {ipc.shunt.count}x{ipc.shunt.unit_mohm:.1f}mOhm ({ipc.shunt.peak_mv:.1f}mV) | {ipc.via_count} vias ({ipc.via_drill_mm}/{ipc.via_pad_mm}mm)")
    print(f"  kicad-cli : {kicad_info['drc_status']}")


if __name__ == "__main__":
    main()
