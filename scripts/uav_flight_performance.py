#!/usr/bin/env python3
"""
[ANALITIK ON HESAP] IHA ucus analizi ve performans hesaplayici.
- Sabit kanat: stall, V_min_power (en uzun kalis), V_best_LD (en uzun menzil), V_max,
  tirmanis hizi (RC), Wh/km, ruzgarli gorev profili ve 4 panelli grafik.
- Multirotor: hover gucu, egim acisi, hiza/ruzgara bagli sure & menzil, 4 panelli grafik.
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


def fixed_wing_perf(args: argparse.Namespace) -> dict[str, Any]:
    rho = isa_rho(args.altitude)
    w_n = args.mass * G
    s_m2 = args.span * args.chord
    ar = args.span / args.chord
    k = 1.0 / (math.pi * args.oswald_e * ar)
    net_wh = args.battery_wh * args.usable_frac * (1.0 - args.reserve_pct / 100.0)

    v_stall = math.sqrt((2.0 * w_n) / (rho * s_m2 * args.cl_max))
    cl_best_ld = math.sqrt(args.cd0 / k)
    v_best_ld = math.sqrt((2.0 * w_n) / (rho * s_m2 * cl_best_ld))
    cl_min_p = math.sqrt(3.0 * args.cd0 / k)
    v_min_p = math.sqrt((2.0 * w_n) / (rho * s_m2 * cl_min_p))
    ld_max = 1.0 / (2.0 * math.sqrt(k * args.cd0))

    def elec_power(v: float, mass_kg: float | None = None) -> float:
        ww = (mass_kg or args.mass) * G
        cl = (2.0 * ww) / (rho * v * v * s_m2)
        cd = args.cd0 + k * cl * cl
        drag = 0.5 * rho * v * v * s_m2 * cd
        return (drag * v) / max(args.prop_eff, 0.1) + args.avionics_w

    # Hiz taramasi
    vs = np.linspace(max(v_stall * 1.05, 4.0), max(args.cruise * 1.9, v_best_ld * 1.7), 160)
    ps = np.array([elec_power(float(v)) for v in vs])
    # Maks duz ucus hizi
    feasible = vs[ps <= args.max_elec_w]
    v_max = float(feasible[-1]) if len(feasible) else 0.0

    # Tirmanis hizi (en dusuk guc hizinda)
    p_min = elec_power(max(v_min_p, v_stall * 1.1))
    p_excess_shaft = max(0.0, (args.max_elec_w - p_min) * args.prop_eff)
    max_rc_ms = p_excess_shaft / w_n
    climb_wh = ((args.climb_m / max(max_rc_ms, 0.5)) * args.max_elec_w) / 3600.0 if args.climb_m > 0 else 0.0
    mission_wh = max(0.0, net_wh - climb_wh)

    p_cruise = elec_power(args.cruise)
    wh_per_km_calm = p_cruise / (args.cruise * 3.6)
    endurance_calm_min = (mission_wh / p_cruise) * 60.0 if p_cruise > 0 else 0.0
    range_calm_km = (endurance_calm_min / 60.0) * args.cruise * 3.6

    # Ruzgarli gidis-donus (round-trip) ortalama yer hizi
    v_out = max(0.5, args.cruise - args.wind)
    v_back = args.cruise + args.wind
    v_rt_avg = (2.0 * v_out * v_back) / (v_out + v_back) if args.wind < args.cruise else 0.0
    range_rt_wind_km = (endurance_calm_min / 60.0) * v_rt_avg * 3.6

    if args.plot:
        import matplotlib.pyplot as plt

        fig, axes = plt.subplots(2, 2, figsize=(10.5, 7.2))
        axes[0, 0].plot(vs, ps, color="#1f6feb", lw=2, label="Gerekli guc")
        axes[0, 0].axhline(args.max_elec_w, color="#dc2626", ls="--", label=f"Maks ({args.max_elec_w:.0f} W)")
        axes[0, 0].axvline(args.cruise, color="#d97706", ls=":", label=f"Seyir ({args.cruise:.1f} m/s)")
        axes[0, 0].set_title("Guc - Hiz Egrisi")
        axes[0, 0].set_xlabel("Hava hizi (m/s)")
        axes[0, 0].set_ylabel("Elektrik gucu (W)")
        axes[0, 0].grid(True, alpha=0.3)
        axes[0, 0].legend(fontsize=8)

        end_vs = (mission_wh / ps) * 60.0
        axes[0, 1].plot(vs, end_vs, color="#059669", lw=2)
        axes[0, 1].axvline(v_min_p, color="#7c3aed", ls="--", label=f"V_minP={v_min_p:.1f} m/s")
        axes[0, 1].set_title("Havada Kalma Suresi - Hiz")
        axes[0, 1].set_xlabel("Hava hizi (m/s)")
        axes[0, 1].set_ylabel("Sure (dk)")
        axes[0, 1].grid(True, alpha=0.3)
        axes[0, 1].legend(fontsize=8)

        ws = np.linspace(0, max(args.cruise * 0.9, 1.0), 60)
        v_avgs = (2.0 * (args.cruise - ws) * (args.cruise + ws)) / (2.0 * args.cruise)
        r_ws = (endurance_calm_min / 60.0) * v_avgs * 3.6
        axes[1, 0].plot(ws, r_ws, color="#ea580c", lw=2)
        axes[1, 0].axvline(args.wind, color="#1f6feb", ls="--", label=f"Test ruzgar={args.wind:.1f} m/s")
        axes[1, 0].set_title("Gidis-Donus Menzil - Ruzgar")
        axes[1, 0].set_xlabel("Ruzgar hizi (m/s)")
        axes[1, 0].set_ylabel("Menzil (km)")
        axes[1, 0].grid(True, alpha=0.3)
        axes[1, 0].legend(fontsize=8)

        d_masses = np.linspace(args.mass * 0.85, args.mass * 1.4, 30)
        d_ends = [(mission_wh / elec_power(args.cruise, float(m))) * 60.0 for m in d_masses]
        axes[1, 1].plot((d_masses - args.mass) * 1000.0, d_ends, color="#0284c7", lw=2)
        axes[1, 1].axvline(0, color="#64748b", ls=":")
        axes[1, 1].set_title("Ek Yuk Duyarliligi (Seyirde)")
        axes[1, 1].set_xlabel("Kutle degisimi (g)")
        axes[1, 1].set_ylabel("Sure (dk)")
        axes[1, 1].grid(True, alpha=0.3)

        fig.suptitle(f"Sabit Kanat Ucus Analizi | AUW={args.mass:.2f} kg | Net={mission_wh:.1f} Wh [Analitik]", fontsize=11)
        plt.tight_layout()
        fig.savefig(args.plot, dpi=150)
        plt.close(fig)

    return {
        "tag": "[ANALITIK ON HESAP]",
        "mode": "fixed_wing",
        "altitude_m": args.altitude,
        "rho_kg_m3": round(rho, 4),
        "aspect_ratio": round(ar, 2),
        "v_stall_ms": round(v_stall, 2),
        "v_min_power_ms": round(v_min_p, 2),
        "v_best_ld_ms": round(v_best_ld, 2),
        "v_cruise_ms": args.cruise,
        "v_max_est_ms": round(v_max, 2),
        "ld_max": round(ld_max, 2),
        "max_rate_of_climb_ms": round(max_rc_ms, 2),
        "climb_energy_wh": round(climb_wh, 2),
        "net_mission_wh": round(mission_wh, 2),
        "cruise_power_w": round(p_cruise, 1),
        "wh_per_km_calm": round(wh_per_km_calm, 2),
        "endurance_calm_min": round(endurance_calm_min, 1),
        "range_calm_km": round(range_calm_km, 1),
        "roundtrip_range_with_wind_km": round(range_rt_wind_km, 1),
    }


def multirotor_perf(args: argparse.Namespace) -> dict[str, Any]:
    rho = isa_rho(args.altitude)
    w_n = args.mass * G
    net_wh = args.battery_wh * args.usable_frac * (1.0 - args.reserve_pct / 100.0)
    eff_total = max(0.15, args.fm * args.elec_eff)

    def mr_power(v_air: float, mass_kg: float | None = None) -> tuple[float, float]:
        ww = (mass_kg or args.mass) * G
        drag = 0.5 * rho * v_air * v_air * args.frontal_area * args.cd
        thrust = math.hypot(ww, drag)
        v_h = math.sqrt(thrust / (2.0 * rho * max(args.disc_area_total, 0.01)))
        p_elec = (thrust * v_h) / eff_total + args.avionics_w
        tilt = math.degrees(math.atan2(drag, ww))
        return p_elec, tilt

    p_hover, _ = mr_power(0.0)
    p_wind_hover, tilt_wind = mr_power(args.wind)
    p_cruise, tilt_cruise = mr_power(args.cruise)

    end_hover_min = (net_wh / p_hover) * 60.0
    end_wind_hover_min = (net_wh / p_wind_hover) * 60.0
    end_cruise_min = (net_wh / p_cruise) * 60.0
    range_calm_km = (end_cruise_min / 60.0) * args.cruise * 3.6
    wh_per_km = p_cruise / max(args.cruise * 3.6, 0.1)

    p_excess = max(0.0, (args.max_elec_w - p_hover) * eff_total)
    max_rc_ms = p_excess / w_n

    if args.plot:
        import matplotlib.pyplot as plt

        fig, axes = plt.subplots(2, 2, figsize=(10.5, 7.2))
        vs = np.linspace(0, max(args.cruise * 1.8, 16.0), 100)
        ps = np.array([mr_power(float(v))[0] for v in vs])
        tilts = np.array([mr_power(float(v))[1] for v in vs])

        axes[0, 0].plot(vs, ps, color="#1f6feb", lw=2)
        axes[0, 0].axhline(args.max_elec_w, color="#dc2626", ls="--", label="Maks guc")
        axes[0, 0].set_title("Multirotor Guc - Hava/Ruzgar Hizi")
        axes[0, 0].set_xlabel("Hiz (m/s)")
        axes[0, 0].set_ylabel("Guc (W)")
        axes[0, 0].grid(True, alpha=0.3)
        axes[0, 0].legend(fontsize=8)

        axes[0, 1].plot(vs, (net_wh / ps) * 60.0, color="#059669", lw=2)
        axes[0, 1].set_title("Havada Kalma Suresi - Hiz")
        axes[0, 1].set_xlabel("Hiz (m/s)")
        axes[0, 1].set_ylabel("Sure (dk)")
        axes[0, 1].grid(True, alpha=0.3)

        axes[1, 0].plot(vs, tilts, color="#ea580c", lw=2)
        axes[1, 0].axhline(30, color="#dc2626", ls=":", label="30° uyari siniri")
        axes[1, 0].set_title("Govde Egim Acisi - Hiz")
        axes[1, 0].set_xlabel("Hiz (m/s)")
        axes[1, 0].set_ylabel("Egim (°)")
        axes[1, 0].grid(True, alpha=0.3)
        axes[1, 0].legend(fontsize=8)

        d_masses = np.linspace(args.mass * 0.85, args.mass * 1.4, 30)
        d_ends = [(net_wh / mr_power(0.0, float(m))[0]) * 60.0 for m in d_masses]
        axes[1, 1].plot((d_masses - args.mass) * 1000.0, d_ends, color="#0284c7", lw=2)
        axes[1, 1].axvline(0, color="#64748b", ls=":")
        axes[1, 1].set_title("Ek Yuk Duyarliligi (Hover)")
        axes[1, 1].set_xlabel("Kutle degisimi (g)")
        axes[1, 1].set_ylabel("Sure (dk)")
        axes[1, 1].grid(True, alpha=0.3)

        fig.suptitle(f"Multirotor Ucus Analizi | AUW={args.mass:.2f} kg | Net={net_wh:.1f} Wh [Analitik]", fontsize=11)
        plt.tight_layout()
        fig.savefig(args.plot, dpi=150)
        plt.close(fig)

    return {
        "tag": "[ANALITIK ON HESAP]",
        "mode": "multirotor",
        "altitude_m": args.altitude,
        "rho_kg_m3": round(rho, 4),
        "net_mission_wh": round(net_wh, 2),
        "hover_power_w": round(p_hover, 1),
        "wind_hover_power_w": round(p_wind_hover, 1),
        "wind_hover_tilt_deg": round(tilt_wind, 1),
        "cruise_power_w": round(p_cruise, 1),
        "cruise_tilt_deg": round(tilt_cruise, 1),
        "wh_per_km_calm": round(wh_per_km, 2),
        "max_rate_of_climb_ms": round(max_rc_ms, 2),
        "endurance_hover_calm_min": round(end_hover_min, 1),
        "endurance_hover_wind_min": round(end_wind_hover_min, 1),
        "endurance_cruise_min": round(end_cruise_min, 1),
        "range_calm_km": round(range_calm_km, 1),
    }


def main() -> None:
    ap = argparse.ArgumentParser(description="IHA ucus performansi ve havada kalma analizi")
    ap.add_argument("--mode", choices=["fixed_wing", "multirotor"], required=True)
    ap.add_argument("--mass", type=float, required=True, help="Kutle (kg)")
    ap.add_argument("--battery-wh", type=float, required=True)
    ap.add_argument("--usable-frac", type=float, default=0.80)
    ap.add_argument("--reserve-pct", type=float, default=20.0)
    ap.add_argument("--max-elec-w", type=float, default=600.0)
    ap.add_argument("--avionics-w", type=float, default=8.0)
    ap.add_argument("--altitude", type=float, default=0.0)
    ap.add_argument("--wind", type=float, default=6.0)
    ap.add_argument("--cruise", type=float, default=16.0)
    ap.add_argument("--climb-m", type=float, default=100.0)
    # Fixed-wing
    ap.add_argument("--span", type=float, default=1.6)
    ap.add_argument("--chord", type=float, default=0.22)
    ap.add_argument("--cl-max", type=float, default=1.35)
    ap.add_argument("--cd0", type=float, default=0.032)
    ap.add_argument("--oswald-e", type=float, default=0.82)
    ap.add_argument("--prop-eff", type=float, default=0.65)
    # Multirotor
    ap.add_argument("--n-motors", type=int, default=4)
    ap.add_argument("--disc-area-total", type=float, default=0.25)
    ap.add_argument("--frontal-area", type=float, default=0.08)
    ap.add_argument("--cd", type=float, default=1.1)
    ap.add_argument("--fm", type=float, default=0.62)
    ap.add_argument("--elec-eff", type=float, default=0.78)
    # Outputs
    ap.add_argument("--plot", type=Path)
    ap.add_argument("--json", type=Path)
    args = ap.parse_args()

    res = fixed_wing_perf(args) if args.mode == "fixed_wing" else multirotor_perf(args)
    print(f"{res['tag']} Mod: {res['mode']}")
    for k, v in res.items():
        if k not in ("tag", "mode"):
            print(f"  {k}: {v}")
    if args.json:
        args.json.write_text(json.dumps(res, indent=2, ensure_ascii=False), encoding="utf-8")


if __name__ == "__main__":
    main()
