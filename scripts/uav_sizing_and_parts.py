#!/usr/bin/env python3
"""
[ANALITIK ON HESAP] IHA parca analizi, kutle butcesi (BOM), 3B agirlik merkezi (CG),
itki-agirlik orani (T/W), ucma suresi ve ESC/pil guvenlik kontrolu.

Kullanim:
  python uav_sizing_and_parts.py --input uav_config.json --output uav_sizing_report.json
  python uav_sizing_and_parts.py --demo
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

G = 9.80665

DEMO_CONFIG: dict[str, Any] = {
    "name": "Ornek_Quad_1600g",
    "platform": "multirotor",  # multirotor | fixed_wing | vtol
    "n_motors": 4,
    "motor_max_thrust_g": 1150,
    "motor_max_current_a": 24.0,
    "motor_hover_current_a": 4.2,
    "esc_cont_current_a": 30.0,
    "battery": {
        "cells": 4,
        "cell_nominal_v": 3.7,
        "capacity_mah": 4500,
        "c_rating": 45,
        "usable_fraction": 0.80,
    },
    "avionics_idle_w": 8.0,
    "mac_mm": None,  # Sabit kanat icin doldurulabilir (or. 220)
    "le_x_mm": 0.0,
    "parts": [
        {"name": "Govde ve kollar (karbon)", "qty": 1, "mass_g": 320, "x_mm": 0, "y_mm": 0, "z_mm": 0},
        {"name": "Motorlar (2306/2806)", "qty": 4, "mass_g": 48, "x_mm": 0, "y_mm": 0, "z_mm": 12},
        {"name": "Pervaneler", "qty": 4, "mass_g": 9, "x_mm": 0, "y_mm": 0, "z_mm": 28},
        {"name": "4-in-1 ESC + Ucus Kontrolcusu", "qty": 1, "mass_g": 55, "x_mm": 0, "y_mm": 0, "z_mm": 10},
        {"name": "LiPo 4S 4500mAh Pil", "qty": 1, "mass_g": 470, "x_mm": -5, "y_mm": 0, "z_mm": -25},
        {"name": "GPS + Telemetri + Alici", "qty": 1, "mass_g": 65, "x_mm": 35, "y_mm": 0, "z_mm": 38},
        {"name": "Kamera / Faydali Yuk", "qty": 1, "mass_g": 350, "x_mm": 40, "y_mm": 0, "z_mm": -35},
        {"name": "Kablo + Baglanti Elemanlari", "qty": 1, "mass_g": 112, "x_mm": 0, "y_mm": 0, "z_mm": 0},
    ],
}


def analyze_uav(cfg: dict[str, Any]) -> dict[str, Any]:
    platform = cfg.get("platform", "multirotor")
    n_motors = int(cfg.get("n_motors", 4 if platform == "multirotor" else 1))
    motor_max_thrust_g = float(cfg["motor_max_thrust_g"])
    motor_max_current_a = float(cfg["motor_max_current_a"])
    motor_hover_current_a = float(cfg.get("motor_hover_current_a", motor_max_current_a * 0.25))
    esc_cont_current_a = float(cfg["esc_cont_current_a"])

    bat = cfg["battery"]
    cells = int(bat["cells"])
    v_nom = float(bat.get("cell_nominal_v", 3.7)) * cells
    cap_ah = float(bat["capacity_mah"]) / 1000.0
    c_rating = float(bat.get("c_rating", 30))
    usable_frac = float(bat.get("usable_fraction", 0.80))
    energy_wh = v_nom * cap_ah
    usable_wh = energy_wh * usable_frac
    bat_max_a = cap_ah * c_rating

    total_mass_g = 0.0
    mx = my = mz = 0.0
    part_rows = []
    for p in cfg["parts"]:
        qty = int(p.get("qty", 1))
        m_total = qty * float(p["mass_g"])
        x = float(p.get("x_mm", 0.0))
        y = float(p.get("y_mm", 0.0))
        z = float(p.get("z_mm", 0.0))
        total_mass_g += m_total
        mx += m_total * x
        my += m_total * y
        mz += m_total * z
        part_rows.append({"name": p["name"], "qty": qty, "total_mass_g": round(m_total, 2), "x_mm": x, "y_mm": y, "z_mm": z})

    cg_x = mx / total_mass_g if total_mass_g else 0.0
    cg_y = my / total_mass_g if total_mass_g else 0.0
    cg_z = mz / total_mass_g if total_mass_g else 0.0

    for row in part_rows:
        row["mass_share_pct"] = round(100.0 * row["total_mass_g"] / total_mass_g, 1) if total_mass_g else 0.0

    total_thrust_g = n_motors * motor_max_thrust_g
    tw_ratio = total_thrust_g / total_mass_g if total_mass_g else 0.0
    peak_total_a = n_motors * motor_max_current_a
    peak_power_w = peak_total_a * v_nom

    hover_total_a = n_motors * motor_hover_current_a
    avionics_w = float(cfg.get("avionics_idle_w", 6.0))
    hover_power_w = hover_total_a * v_nom + avionics_w
    est_flight_min = (usable_wh / hover_power_w) * 60.0 if hover_power_w > 0 else 0.0

    warnings: list[str] = []
    if platform == "multirotor":
        if tw_ratio < 1.8:
            warnings.append(f"Itki-agirlik orani dusuk (T/W={tw_ratio:.2f}). Guvenli ucus ve ruzgar tepkisi icin >= 2.0 onerilir.")
    else:
        if tw_ratio < 0.35:
            warnings.append(f"Sabit kanat itki-agirlik orani dusuk (T/W={tw_ratio:.2f}). En az 0.35-0.50 onerilir.")

    if motor_max_current_a > 0.85 * esc_cont_current_a:
        warnings.append(
            f"Motor tepe akimi ({motor_max_current_a:.1f} A), ESC surekli akiminin %85'ini ({0.85*esc_cont_current_a:.1f} A) asiyor."
        )
    if peak_total_a > bat_max_a:
        warnings.append(
            f"Toplam tepe akimi ({peak_total_a:.1f} A), pil surekli C-rate sinirini ({bat_max_a:.1f} A) asiyor."
        )

    cg_mac_pct = None
    if cfg.get("mac_mm"):
        mac = float(cfg["mac_mm"])
        le_x = float(cfg.get("le_x_mm", 0.0))
        cg_mac_pct = round(100.0 * (cg_x - le_x) / mac, 1)
        if not (22.0 <= cg_mac_pct <= 35.0):
            warnings.append(f"Sabit kanat CG konumu %{cg_mac_pct:.1f} MAC; tipik guvenli aralik %25-%33 MAC.")

    return {
        "tag": "[ANALITIK ON HESAP]",
        "name": cfg.get("name", "IHA"),
        "platform": platform,
        "total_mass_g": round(total_mass_g, 2),
        "total_mass_kg": round(total_mass_g / 1000.0, 4),
        "weight_n": round((total_mass_g / 1000.0) * G, 3),
        "cg_mm": {"x": round(cg_x, 2), "y": round(cg_y, 2), "z": round(cg_z, 2)},
        "cg_mac_pct": cg_mac_pct,
        "propulsion": {
            "n_motors": n_motors,
            "total_max_thrust_g": round(total_thrust_g, 1),
            "thrust_to_weight": round(tw_ratio, 3),
            "peak_total_current_a": round(peak_total_a, 1),
            "peak_power_w": round(peak_power_w, 1),
            "esc_utilization_pct": round(100.0 * motor_max_current_a / esc_cont_current_a, 1) if esc_cont_current_a else None,
        },
        "battery": {
            "cells": cells,
            "nominal_v": round(v_nom, 2),
            "energy_wh": round(energy_wh, 2),
            "usable_wh": round(usable_wh, 2),
            "max_continuous_a": round(bat_max_a, 1),
            "est_hover_or_cruise_power_w": round(hover_power_w, 1),
            "est_flight_time_min": round(est_flight_min, 1),
        },
        "parts": part_rows,
        "warnings": warnings,
        "status": "PASS" if not warnings else "REVIEW",
    }


def print_summary(res: dict[str, Any]) -> None:
    print(f"{res['tag']} {res['name']} ({res['platform']})")
    print(f"  Toplam kutle (AUW) : {res['total_mass_g']:.1f} g ({res['weight_n']:.2f} N)")
    cg = res["cg_mm"]
    print(f"  Agirlik merkezi CG : x={cg['x']:.1f} mm, y={cg['y']:.1f} mm, z={cg['z']:.1f} mm")
    if res["cg_mac_pct"] is not None:
        print(f"  CG (% MAC)         : %{res['cg_mac_pct']:.1f}")
    p = res["propulsion"]
    print(f"  Itki-agirlik (T/W) : {p['thrust_to_weight']:.2f} (toplam maks itki: {p['total_max_thrust_g']:.0f} g)")
    print(f"  Tepe akim / guc    : {p['peak_total_current_a']:.1f} A / {p['peak_power_w']:.0f} W (ESC yuklenme: %{p['esc_utilization_pct']})")
    b = res["battery"]
    print(f"  Pil                : {b['cells']}S ({b['nominal_v']} V), {b['energy_wh']:.1f} Wh (kullanilabilir {b['usable_wh']:.1f} Wh)")
    print(f"  Tahmini ucus suresi: {b['est_flight_time_min']:.1f} dk (@ {b['est_hover_or_cruise_power_w']:.1f} W)")
    print(f"  Durum              : {res['status']}")
    for w in res["warnings"]:
        print(f"  [UYARI] {w}")


def main() -> None:
    ap = argparse.ArgumentParser(description="IHA kutle/CG/itki/pil analizi")
    ap.add_argument("--input", type=Path, help="Girdi JSON dosyasi")
    ap.add_argument("--output", type=Path, help="Cikti JSON dosyasi")
    ap.add_argument("--demo", action="store_true", help="Ornek quadcopter uzerinde calistir")
    args = ap.parse_args()

    if args.demo or not args.input:
        cfg = DEMO_CONFIG
    else:
        cfg = json.loads(args.input.read_text(encoding="utf-8"))

    res = analyze_uav(cfg)
    print_summary(res)
    if args.output:
        args.output.write_text(json.dumps(res, indent=2, ensure_ascii=False), encoding="utf-8")
        print(f"  Rapor yazildi      : {args.output}")


if __name__ == "__main__":
    main()
