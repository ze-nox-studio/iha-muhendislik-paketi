#!/usr/bin/env python3
"""
[ANALITIK ON HESAP] Raymer / Sadraey W/S - T/W Eslesme Grafigi (Matching Plot).

Kisit denklemleri (ISA atmosfer yogunlugu rho(h)):
  1. Stall hizi siniri (dikey ust sinir): (W/S)_max = 0.5 * rho * V_stall^2 * CL_max
  2. Seyir hizi (duz ucus):   T/W = q_c * CD0 / (W/S) + k * (W/S) / q_c
  3. Maksimum hiz / dash:     T/W = q_m * CD0 / (W/S) + k * (W/S) / q_m
  4. Tirmanis hizi (ROC):     T/W = ROC / V_cl + q_cl * CD0 / (W/S) + k * (W/S) / q_cl
  5. Kalkis / el atisi marji: Sadraey yer kosusu veya el atis ivme modeli (fixed_wing)
     (VTOL modunda dikey kalkis kaldirma motorlarinca yapildigi icin ayri not dusulur.)

Cikti JSON:
  design_point_ws, design_point_tw, wing_area_m2, wingspan_m, chord_m, min_thrust_n ...
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

import numpy as np

G = 9.80665
R_AIR = 287.058


def isa_rho(alt_m: float) -> float:
    t0, p0, lapse = 288.15, 101325.0, 0.0065
    h = max(0.0, min(alt_m, 11000.0))
    t = t0 - lapse * h
    p = p0 * (t / t0) ** (G / (R_AIR * lapse))
    return p / (R_AIR * t)


def tw_steady_level(ws: np.ndarray, rho: float, v_ms: float, cd0: float, k: float) -> np.ndarray:
    q = 0.5 * rho * v_ms * v_ms
    return (q * cd0 / ws) + (k * ws / q)


def tw_climb(ws: np.ndarray, rho: float, roc_ms: float, cd0: float, k: float, cl_max: float) -> tuple[np.ndarray, np.ndarray]:
    """Her W/S icin en iyi tirmanis hizinda (min 1.2*V_stall) gerekli T/W."""
    # Sabit itki icin en iyi L/D hizi: CL = sqrt(CD0 / k)
    cl_best_ld = math.sqrt(cd0 / k)
    v_stall = np.sqrt((2.0 * ws) / (rho * cl_max))
    v_best_ld = np.sqrt((2.0 * ws) / (rho * cl_best_ld))
    v_cl = np.maximum(1.2 * v_stall, v_best_ld)
    q = 0.5 * rho * v_cl * v_cl
    tw = (roc_ms / v_cl) + (q * cd0 / ws) + (k * ws / q)
    return tw, v_cl


def tw_takeoff_or_launch(
    ws: np.ndarray,
    rho: float,
    cl_max: float,
    cd0: float,
    k: float,
    s_to_m: float,
    v_throw_ms: float,
    mu: float,
    cl_to: float,
    cd_to_delta: float,
) -> np.ndarray:
    """Raymer/Sadraey ortalama hizli kalkis / el atisi ivmelenme denklemi."""
    v_stall = np.sqrt((2.0 * ws) / (rho * cl_max))
    v_lof = 1.15 * v_stall
    v_avg = 0.7 * v_lof
    q_avg = 0.5 * rho * v_avg * v_avg
    cd_to = cd0 + cd_to_delta + k * cl_to * cl_to
    accel_term = np.maximum(0.0, (v_lof * v_lof - v_throw_ms * v_throw_ms)) / (2.0 * G * max(s_to_m, 1.0))
    aero_term = (q_avg * cd_to / ws) + mu * np.maximum(0.0, 1.0 - (q_avg * cl_to / ws))
    return accel_term + aero_term


def compute_matching(
    mode: str,
    mass_kg: float,
    altitude_m: float,
    aspect_ratio: float,
    oswald_e: float,
    cl_max: float,
    cd0: float,
    v_stall_ms: float,
    v_cruise_ms: float,
    v_dash_ms: float,
    roc_ms: float,
    s_to_m: float,
    v_throw_ms: float,
    mu_ground: float,
    launch_type: str,
    cruise_lapse: float,
    tw_margin: float,
    plot_path: Path | None,
) -> dict[str, Any]:
    rho = isa_rho(altitude_m)
    weight_n = mass_kg * G
    k = 1.0 / (math.pi * oswald_e * aspect_ratio)

    # 1. Stall siniri (N/m^2)
    ws_stall = 0.5 * rho * (v_stall_ms ** 2) * cl_max

    ws_min = max(15.0, 0.25 * ws_stall)
    ws_max = max(ws_stall * 1.35, 110.0)
    ws = np.linspace(ws_min, ws_max, 300)

    # 2. Seyir ve maks hiz (dinamik itki -> statik esdeger icin cruise_lapse ile bol)
    lapse = max(0.35, min(cruise_lapse, 1.0))
    tw_cruise_dyn = tw_steady_level(ws, rho, v_cruise_ms, cd0, k)
    tw_cruise = tw_cruise_dyn / lapse

    tw_dash_dyn = tw_steady_level(ws, rho, v_dash_ms, cd0, k)
    tw_dash = tw_dash_dyn / max(0.30, lapse * 0.90)

    # 3. Tirmanis hizi (ROC)
    tw_roc_dyn, v_cl_arr = tw_climb(ws, rho, roc_ms, cd0, k, cl_max)
    tw_roc = tw_roc_dyn / min(1.0, lapse * 1.08)

    # 4. Kalkis / el atis
    if mode == "vtol":
        tw_to = np.full_like(ws, 0.0)
        to_label = "VTOL dikey kalkis (kaldirma motorlari)"
    elif launch_type == "hand_launch":
        tw_to = tw_takeoff_or_launch(ws, rho, cl_max, cd0, k, s_to_m, v_throw_ms, 0.0, 0.45, 0.015)
        to_label = f"El atisi (v0={v_throw_ms:.1f} m/s, s={s_to_m:.0f} m)"
    else:
        tw_to = tw_takeoff_or_launch(ws, rho, cl_max, cd0, k, s_to_m, 0.0, mu_ground, 0.55, 0.020)
        to_label = f"Pist kalkisi (s={s_to_m:.0f} m, mu={mu_ground:.2f})"

    # Tum kisitlarin zarfi
    tw_envelope = np.maximum.reduce([tw_cruise, tw_dash, tw_roc, tw_to])

    # Tasarim noktasi secimi: stall sinirinin %82'si ve seyir en iyi L/D yuklemesi arasinda
    q_c = 0.5 * rho * v_cruise_ms * v_cruise_ms
    ws_opt_ld = q_c * math.sqrt(cd0 / k)
    ws_design = float(min(0.82 * ws_stall, ws_opt_ld))
    ws_design = max(ws_min + 2.0, ws_design)

    # Tasarim noktasindaki kisit degerleri
    def interp_val(arr: np.ndarray) -> float:
        return float(np.interp(ws_design, ws, arr))

    c_vals = {
        "cruise": interp_val(tw_cruise),
        "dash": interp_val(tw_dash),
        "climb": interp_val(tw_roc),
        "takeoff_launch": interp_val(tw_to),
    }
    binding_name = max(c_vals, key=lambda name: c_vals[name])
    tw_min_req = max(c_vals.values())
    # Minimum pratik statik T/W tabani (FW itici guvenligi / VTOL itici gecis marji)
    tw_floor = 0.35 if mode == "vtol" else 0.45
    tw_design = max(tw_floor, tw_min_req * tw_margin)

    # Geometri ve itki
    wing_area_m2 = weight_n / ws_design
    wingspan_m = math.sqrt(aspect_ratio * wing_area_m2)
    chord_m = wing_area_m2 / wingspan_m
    min_thrust_n = tw_min_req * weight_n
    design_thrust_n = tw_design * weight_n

    v_stall_actual = math.sqrt((2.0 * ws_design) / (rho * cl_max))
    cl_cruise = ws_design / q_c
    cd_cruise = cd0 + k * cl_cruise * cl_cruise
    ld_cruise = cl_cruise / cd_cruise
    v_climb_design = float(np.interp(ws_design, ws, v_cl_arr))

    warnings: list[str] = []
    if v_cruise_ms < 1.3 * v_stall_actual:
        warnings.append(f"Seyir hizi ({v_cruise_ms:.1f} m/s) tasarim stall hizinin ({v_stall_actual:.1f} m/s) 1.3 katindan dusuk.")
    if tw_design > 1.2:
        warnings.append(f"Gerekli statik T/W cok yuksek ({tw_design:.2f}); tirmanis/kalkis hedefini veya suruklemeyi gozden gecir.")
    if wingspan_m > 3.2:
        warnings.append(f"Kanat acikligi buyuk ({wingspan_m:.2f} m); tasima/uretim icin AR veya kutle gozden gecirilebilir.")

    if plot_path:
        import matplotlib.pyplot as plt

        plot_path.parent.mkdir(parents=True, exist_ok=True)
        fig, ax = plt.subplots(figsize=(9.5, 6.2))
        ax.plot(ws, tw_cruise, lw=2.0, color="#1f6feb", label=f"Seyir ({v_cruise_ms:.1f} m/s, lapse={lapse:.2f})")
        ax.plot(ws, tw_dash, lw=1.8, color="#7c3aed", ls="--", label=f"Dash / RTH ({v_dash_ms:.1f} m/s)")
        ax.plot(ws, tw_roc, lw=2.0, color="#059669", label=f"Tirmanis (ROC={roc_ms:.1f} m/s)")
        if mode != "vtol":
            ax.plot(ws, tw_to, lw=2.0, color="#ea580c", label=to_label)
        else:
            ax.axhline(tw_floor, lw=1.5, color="#ea580c", ls=":", label=f"VTOL itici taban (T/W={tw_floor:.2f})")

        ax.axvline(ws_stall, lw=2.2, color="#dc2626", ls="-.", label=f"Stall siniri (V_s={v_stall_ms:.1f} m/s, {ws_stall:.1f} N/m²)")

        # Uygun tasarim bolgesi
        mask = ws <= ws_stall
        y_top = float(max(np.max(tw_envelope[mask]) * 1.45, tw_design * 1.35, 0.85))
        y_top = min(y_top, 2.0)
        ax.fill_between(ws[mask], np.maximum(tw_envelope[mask], 0.0), y_top, color="#16a34a", alpha=0.14, label="Uygun Tasarim Bolgesi")

        # Tasarim noktasi
        ax.scatter([ws_design], [tw_design], s=140, color="#dc2626", edgecolor="white", linewidth=1.8, zorder=10, label="Secilen Tasarim Noktasi")
        ax.annotate(
            f"W/S = {ws_design:.1f} N/m² ({ws_design/G:.2f} kg/m²)\n"
            f"T/W = {tw_design:.2f} (min {tw_min_req:.2f})\n"
            f"S = {wing_area_m2:.3f} m² | b = {wingspan_m:.2f} m | c = {chord_m*1000:.0f} mm\n"
            f"T_min = {min_thrust_n:.1f} N ({min_thrust_n/G*1000:.0f} g)\n"
            f"Kisitlayici: {binding_name}",
            xy=(ws_design, tw_design),
            xytext=(ws_min + 0.04 * (ws_max - ws_min), y_top * 0.68),
            fontsize=8.5,
            bbox=dict(boxstyle="round,pad=0.45", facecolor="white", edgecolor="#334155", alpha=0.92),
            arrowprops=dict(arrowstyle="->", color="#dc2626", lw=1.4),
        )

        ax.set_xlim(float(ws[0]), float(ws[-1]))
        ax.set_ylim(0.0, y_top)
        ax.set_xlabel("Kanat Yuklemesi W/S (N/m²)")
        ax.set_ylabel("Statik Itki / Agirlik Orani T₀/W (-)")
        ax.set_title(
            f"Raymer / Sadraey Eslesme Grafigi ({mode.upper()}) | m={mass_kg:.2f} kg | AR={aspect_ratio:.1f} | h={altitude_m:.0f} m [ANALITIK ON HESAP]",
            fontsize=10.5,
            fontweight="bold",
        )
        ax.grid(True, alpha=0.3)
        ax.legend(loc="upper right", fontsize=8, framealpha=0.92)
        plt.tight_layout()
        fig.savefig(plot_path, dpi=160)
        plt.close(fig)

    return {
        "tag": "[ANALITIK ON HESAP]",
        "mode": mode,
        "mass_kg": round(mass_kg, 4),
        "weight_n": round(weight_n, 3),
        "altitude_m": altitude_m,
        "rho_kg_m3": round(rho, 4),
        "aspect_ratio": aspect_ratio,
        "oswald_e": oswald_e,
        "cl_max": cl_max,
        "cd0": cd0,
        "k_induced": round(k, 5),
        "design_point_ws": round(ws_design, 2),
        "design_point_ws_kg_m2": round(ws_design / G, 3),
        "design_point_tw": round(tw_design, 3),
        "min_required_tw": round(tw_min_req, 3),
        "binding_constraint": binding_name,
        "wing_area_m2": round(wing_area_m2, 4),
        "wingspan_m": round(wingspan_m, 3),
        "chord_m": round(chord_m, 4),
        "min_thrust_n": round(min_thrust_n, 2),
        "min_thrust_g": round((min_thrust_n / G) * 1000.0, 1),
        "design_thrust_n": round(design_thrust_n, 2),
        "design_thrust_g": round((design_thrust_n / G) * 1000.0, 1),
        "ws_stall_limit_n_m2": round(ws_stall, 2),
        "v_stall_target_ms": v_stall_ms,
        "v_stall_design_ms": round(v_stall_actual, 2),
        "v_cruise_ms": v_cruise_ms,
        "v_dash_ms": v_dash_ms,
        "v_climb_design_ms": round(v_climb_design, 2),
        "cl_cruise": round(cl_cruise, 3),
        "cd_cruise": round(cd_cruise, 4),
        "ld_cruise": round(ld_cruise, 2),
        "constraints_at_design": {name: round(val, 3) for name, val in c_vals.items()},
        "cruise_thrust_lapse": lapse,
        "warnings": warnings,
        "status": "PASS" if not warnings else "REVIEW",
    }


def main() -> None:
    ap = argparse.ArgumentParser(description="Raymer/Sadraey W/S vs T/W Matching Plot")
    ap.add_argument("--mode", choices=["fixed_wing", "vtol"], default="fixed_wing")
    ap.add_argument("--mass", type=float, required=True, help="Toplam kutle AUW (kg)")
    ap.add_argument("--altitude", type=float, default=100.0, help="Ucus irtifasi (m)")
    ap.add_argument("--aspect-ratio", type=float, default=8.5, help="Kanat aciklik orani AR")
    ap.add_argument("--oswald-e", type=float, default=0.80)
    ap.add_argument("--cl-max", type=float, default=1.35)
    ap.add_argument("--cd0", type=float, default=0.032)
    ap.add_argument("--v-stall", type=float, default=10.0, help="Hedef maks stall hizi (m/s)")
    ap.add_argument("--v-cruise", type=float, default=18.0, help="Hedef seyir hizi (m/s)")
    ap.add_argument("--v-dash", type=float, default=24.0, help="Hedef dash/RTH hizi (m/s)")
    ap.add_argument("--roc", type=float, default=3.0, help="Hedef tirmanis hizi (m/s)")
    ap.add_argument("--launch", choices=["hand_launch", "runway"], default="hand_launch")
    ap.add_argument("--s-to-m", type=float, default=14.0, help="Kalkis veya el atis ivme mesafesi (m)")
    ap.add_argument("--v-throw", type=float, default=6.0, help="El atis baslangic hizi (m/s)")
    ap.add_argument("--mu-ground", type=float, default=0.04, help="Pist surtunme katsayisi")
    ap.add_argument("--cruise-lapse", type=float, default=0.68, help="Sabit hatve pervane seyir/statik itki orani")
    ap.add_argument("--tw-margin", type=float, default=1.15, help="T/W guvenlik carpani")
    ap.add_argument("--plot", type=Path, help="PNG cikti yolu")
    ap.add_argument("--json", type=Path, help="JSON cikti yolu")
    args = ap.parse_args()

    res = compute_matching(
        mode=args.mode,
        mass_kg=args.mass,
        altitude_m=args.altitude,
        aspect_ratio=args.aspect_ratio,
        oswald_e=args.oswald_e,
        cl_max=args.cl_max,
        cd0=args.cd0,
        v_stall_ms=args.v_stall,
        v_cruise_ms=args.v_cruise,
        v_dash_ms=args.v_dash,
        roc_ms=args.roc,
        s_to_m=args.s_to_m,
        v_throw_ms=args.v_throw,
        mu_ground=args.mu_ground,
        launch_type=args.launch,
        cruise_lapse=args.cruise_lapse,
        tw_margin=args.tw_margin,
        plot_path=args.plot,
    )

    print(f"{res['tag']} Matching Plot ({res['mode']}) | Durum: {res['status']}")
    print(f"  Tasarim W/S : {res['design_point_ws']:.2f} N/m² ({res['design_point_ws_kg_m2']:.2f} kg/m²)")
    print(f"  Tasarim T/W : {res['design_point_tw']:.3f} (min {res['min_required_tw']:.3f}, kisit: {res['binding_constraint']})")
    print(f"  Kanat       : S={res['wing_area_m2']:.4f} m² | b={res['wingspan_m']:.3f} m | c={res['chord_m']*1000:.1f} mm (AR={res['aspect_ratio']})")
    print(f"  Itki        : min={res['min_thrust_n']:.2f} N ({res['min_thrust_g']:.0f} g) | tasarim={res['design_thrust_n']:.2f} N ({res['design_thrust_g']:.0f} g)")
    print(f"  Seyir       : CL={res['cl_cruise']:.3f} | CD={res['cd_cruise']:.4f} | L/D={res['ld_cruise']:.2f} | V_stall={res['v_stall_design_ms']:.2f} m/s")
    for w in res["warnings"]:
        print(f"  [UYARI] {w}")

    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps(res, indent=2, ensure_ascii=False), encoding="utf-8")


if __name__ == "__main__":
    main()
