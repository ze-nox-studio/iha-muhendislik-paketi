#!/usr/bin/env python3
"""
[ANALITIK ON HESAP] IHA aerodinamik ve ruzgar testi araci.
- Standart atmosfer yogunlugu rho(h) ve viskozite mu(T)
- Sabit kanat: stall hizi, Reynolds sayisi, indüklenmis surukleme, L/D, gerekli guc ve karsi/yan ruzgar marji
- Multirotor: ruzgar surukleme kuvveti, govde egim acisi ve ruzgarda gerekli itki/guc artisi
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


def isa_atmosphere(alt_m: float) -> tuple[float, float, float]:
    """Basit troposferik ISA modeli: (rho kg/m3, temp K, dynamic viscosity Pa*s)."""
    t0 = 288.15
    p0 = 101325.0
    lapse = 0.0065
    h = max(0.0, min(alt_m, 11000.0))
    t = t0 - lapse * h
    p = p0 * (t / t0) ** (G / (R_AIR * lapse))
    rho = p / (R_AIR * t)
    # Sutherland kanunu
    mu = 1.716e-5 * (t / 273.15) ** 1.5 * (273.15 + 110.4) / (t + 110.4)
    return rho, t, mu


def analyze_fixed_wing(
    mass_kg: float,
    span_m: float,
    chord_m: float,
    cl_max: float,
    cd0: float,
    cruise_ms: float,
    wind_ms: float,
    altitude_m: float,
    oswald_e: float,
    prop_eff: float,
    plot_path: Path | None,
) -> dict[str, Any]:
    rho, temp_k, mu = isa_atmosphere(altitude_m)
    weight_n = mass_kg * G
    area_m2 = span_m * chord_m
    ar = span_m / chord_m
    k = 1.0 / (math.pi * oswald_e * ar)

    v_stall = math.sqrt((2.0 * weight_n) / (rho * area_m2 * cl_max))
    wing_loading_kg_m2 = mass_kg / area_m2
    cl_cruise = (2.0 * weight_n) / (rho * (cruise_ms ** 2) * area_m2)
    cd_ind = k * (cl_cruise ** 2)
    cd_total = cd0 + cd_ind
    drag_n = 0.5 * rho * (cruise_ms ** 2) * area_m2 * cd_total
    ld_cruise = cl_cruise / cd_total if cd_total > 0 else 0.0
    ld_max = 1.0 / (2.0 * math.sqrt(k * cd0)) if (k * cd0) > 0 else 0.0
    re_cruise = rho * cruise_ms * chord_m / mu

    shaft_power_w = drag_n * cruise_ms
    elec_power_w = shaft_power_w / prop_eff if prop_eff > 0 else shaft_power_w
    headwind_groundspeed_ms = cruise_ms - wind_ms
    crab_angle_deg = math.degrees(math.asin(min(1.0, wind_ms / cruise_ms))) if cruise_ms > 0 else 90.0

    # Hiz taramasi grafigi
    v_min = max(v_stall * 1.05, 4.0)
    v_max = max(cruise_ms * 1.6, v_min + 10.0)
    vs = np.linspace(v_min, v_max, 120)
    cls = (2.0 * weight_n) / (rho * (vs ** 2) * area_m2)
    cds = cd0 + k * (cls ** 2)
    drags = 0.5 * rho * (vs ** 2) * area_m2 * cds
    lds = cls / cds
    powers_w = drags * vs / max(prop_eff, 0.1)

    if plot_path:
        import matplotlib.pyplot as plt

        fig, axes = plt.subplots(1, 2, figsize=(10.5, 4.2))
        axes[0].plot(vs, lds, linewidth=2, color="#1f6feb", label="L/D orani")
        axes[0].axvline(cruise_ms, color="#d97706", linestyle="--", label=f"Seyir ({cruise_ms:.1f} m/s)")
        axes[0].axvline(v_stall, color="#dc2626", linestyle=":", label=f"Stall ({v_stall:.1f} m/s)")
        axes[0].set_xlabel("Hava hizi (m/s)")
        axes[0].set_ylabel("L/D (verim)")
        axes[0].set_title("Sabit Kanat L/D Egrisi [Analitik]")
        axes[0].grid(True, alpha=0.3)
        axes[0].legend(fontsize=8)

        axes[1].plot(vs, powers_w, linewidth=2, color="#059669", label="Gerekli elektrik gucu")
        axes[1].axvline(cruise_ms, color="#d97706", linestyle="--", label=f"Seyir: {elec_power_w:.0f} W")
        axes[1].set_xlabel("Hava hizi (m/s)")
        axes[1].set_ylabel("Guc (W)")
        axes[1].set_title("Hiza Gore Gerekli Guc [Analitik]")
        axes[1].grid(True, alpha=0.3)
        axes[1].legend(fontsize=8)

        plt.tight_layout()
        fig.savefig(plot_path, dpi=150)
        plt.close(fig)

    warnings = []
    if cruise_ms < 1.3 * v_stall:
        warnings.append(f"Seyir hizi stall hizina cok yakin ({cruise_ms:.1f} vs {v_stall:.1f} m/s). En az 1.3x stall onerilir.")
    if cruise_ms < 1.5 * wind_ms:
        warnings.append(f"Karsi ruzgar ({wind_ms:.1f} m/s) seyir hizinin ({cruise_ms:.1f} m/s) yuksek bir orani; RTH icin >= 1.5x marj onerilir.")

    return {
        "tag": "[ANALITIK ON HESAP]",
        "mode": "fixed_wing",
        "altitude_m": altitude_m,
        "air_density_kg_m3": round(rho, 4),
        "temp_c": round(temp_k - 273.15, 2),
        "wing_area_m2": round(area_m2, 4),
        "aspect_ratio": round(ar, 2),
        "wing_loading_kg_m2": round(wing_loading_kg_m2, 2),
        "stall_speed_ms": round(v_stall, 2),
        "cruise_speed_ms": cruise_ms,
        "reynolds_cruise": round(re_cruise, 0),
        "cl_cruise": round(cl_cruise, 3),
        "cd_total_cruise": round(cd_total, 4),
        "drag_cruise_n": round(drag_n, 2),
        "ld_cruise": round(ld_cruise, 2),
        "ld_max_est": round(ld_max, 2),
        "elec_power_cruise_w": round(elec_power_w, 1),
        "wind_test_ms": wind_ms,
        "headwind_groundspeed_ms": round(headwind_groundspeed_ms, 2),
        "crosswind_crab_angle_deg": round(crab_angle_deg, 1),
        "warnings": warnings,
        "status": "PASS" if not warnings else "REVIEW",
    }


def analyze_multirotor(
    mass_kg: float,
    frontal_area_m2: float,
    cd: float,
    wind_ms: float,
    altitude_m: float,
    plot_path: Path | None,
) -> dict[str, Any]:
    rho, temp_k, _ = isa_atmosphere(altitude_m)
    weight_n = mass_kg * G
    drag_n = 0.5 * rho * (wind_ms ** 2) * frontal_area_m2 * cd
    req_thrust_n = math.hypot(weight_n, drag_n)
    tilt_deg = math.degrees(math.atan2(drag_n, weight_n))
    thrust_increase_pct = 100.0 * (req_thrust_n / weight_n - 1.0)
    # Aktuator disk yaklasimiyla guc ~ T^(3/2)
    power_factor = (req_thrust_n / weight_n) ** 1.5

    winds = np.linspace(0, max(wind_ms * 1.4, 15.0), 100)
    drags = 0.5 * rho * (winds ** 2) * frontal_area_m2 * cd
    tilts = np.degrees(np.arctan2(drags, weight_n))
    pfactors = (np.hypot(weight_n, drags) / weight_n) ** 1.5

    if plot_path:
        import matplotlib.pyplot as plt

        fig, axes = plt.subplots(1, 2, figsize=(10.5, 4.2))
        axes[0].plot(winds, tilts, linewidth=2, color="#1f6feb")
        axes[0].axvline(wind_ms, color="#d97706", linestyle="--", label=f"{wind_ms:.1f} m/s -> {tilt_deg:.1f}°")
        axes[0].set_xlabel("Ruzgar hizi (m/s)")
        axes[0].set_ylabel("Egim / pitch acisi (derece)")
        axes[0].set_title("Multirotor Ruzgar Egim Acisi [Analitik]")
        axes[0].grid(True, alpha=0.3)
        axes[0].legend(fontsize=8)

        axes[1].plot(winds, (pfactors - 1.0) * 100.0, linewidth=2, color="#dc2626")
        axes[1].axvline(wind_ms, color="#d97706", linestyle="--", label=f"+{(power_factor - 1.0)*100:.1f}% guc")
        axes[1].set_xlabel("Ruzgar hizi (m/s)")
        axes[1].set_ylabel("Ekstra guc ihtiyaci (%)")
        axes[1].set_title("Ruzgarda Hover Guc Artisi [Analitik]")
        axes[1].grid(True, alpha=0.3)
        axes[1].legend(fontsize=8)

        plt.tight_layout()
        fig.savefig(plot_path, dpi=150)
        plt.close(fig)

    warnings = []
    if tilt_deg > 30.0:
        warnings.append(f"Ruzgarda gereken egim acisi cok yuksek ({tilt_deg:.1f}°). On alan kucultulmeli veya itki artirilmali.")

    return {
        "tag": "[ANALITIK ON HESAP]",
        "mode": "multirotor",
        "altitude_m": altitude_m,
        "air_density_kg_m3": round(rho, 4),
        "temp_c": round(temp_k - 273.15, 2),
        "wind_test_ms": wind_ms,
        "drag_force_n": round(drag_n, 2),
        "required_thrust_n": round(req_thrust_n, 2),
        "thrust_increase_pct": round(thrust_increase_pct, 1),
        "tilt_angle_deg": round(tilt_deg, 1),
        "est_power_multiplier": round(power_factor, 3),
        "warnings": warnings,
        "status": "PASS" if not warnings else "REVIEW",
    }


def main() -> None:
    ap = argparse.ArgumentParser(description="IHA aerodinamik ve ruzgar testi")
    ap.add_argument("--mode", choices=["fixed_wing", "multirotor"], required=True)
    ap.add_argument("--mass", type=float, required=True, help="Kutle (kg)")
    ap.add_argument("--altitude", type=float, default=0.0, help="Irtifa (m)")
    ap.add_argument("--wind", type=float, default=10.0, help="Test ruzgar hizi (m/s)")
    # Sabit kanat
    ap.add_argument("--span", type=float, default=1.6, help="Kanat acikligi (m)")
    ap.add_argument("--chord", type=float, default=0.22, help="Ortalama veter (m)")
    ap.add_argument("--cl-max", type=float, default=1.35)
    ap.add_argument("--cd0", type=float, default=0.032)
    ap.add_argument("--cruise", type=float, default=18.0, help="Seyir hizi (m/s)")
    ap.add_argument("--oswald-e", type=float, default=0.82)
    ap.add_argument("--prop-eff", type=float, default=0.65)
    # Multirotor
    ap.add_argument("--frontal-area", type=float, default=0.08, help="Ruzgara dik alan (m2)")
    ap.add_argument("--cd", type=float, default=1.1, help="Surukleme katsayisi")
    # Ciktilar
    ap.add_argument("--plot", type=Path, help="Grafik PNG yolu")
    ap.add_argument("--json", type=Path, help="Rapor JSON yolu")
    args = ap.parse_args()

    if args.mode == "fixed_wing":
        res = analyze_fixed_wing(
            args.mass, args.span, args.chord, args.cl_max, args.cd0,
            args.cruise, args.wind, args.altitude, args.oswald_e, args.prop_eff, args.plot,
        )
    else:
        res = analyze_multirotor(args.mass, args.frontal_area, args.cd, args.wind, args.altitude, args.plot)

    print(f"{res['tag']} Mod: {res['mode']} | Durum: {res['status']}")
    for k, v in res.items():
        if k not in ("tag", "mode", "status", "warnings"):
            print(f"  {k}: {v}")
    for w in res["warnings"]:
        print(f"  [UYARI] {w}")
    if args.json:
        args.json.write_text(json.dumps(res, indent=2, ensure_ascii=False), encoding="utf-8")


if __name__ == "__main__":
    main()
