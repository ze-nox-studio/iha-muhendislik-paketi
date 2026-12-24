#!/usr/bin/env python3
"""
[ANALITIK ON HESAP] IHA statik yapisal mukavemet ve yuk testi araci.
- Kanat spar (eliptik veya duzgun dagilmis yuk altinda ankastre kiris)
- Multirotor kol (ucta motor itki noktasi yuklu ankastre kiris)
Kesme kuvveti V(y), egilme momenti M(y), maksimum gerilme, sehim, guvenlik katsayisi (FoS)
ve 3 panelli PNG diyagrami uretir.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

import numpy as np

G = 9.80665


def section_properties(args: argparse.Namespace) -> tuple[float, float, float, str]:
    """(I_m4, c_m, area_m2, label) dondurur."""
    if args.profile == "tube":
        od = args.od_mm * 1e-3
        id_ = args.id_mm * 1e-3
        if id_ >= od:
            raise ValueError("id-mm degeri od-mm degerinden kucuk olmalidir.")
        i = math.pi * (od ** 4 - id_ ** 4) / 64.0
        c = od / 2.0
        area = math.pi * (od ** 2 - id_ ** 2) / 4.0
        return i, c, area, f"Tup OD={args.od_mm}mm ID={args.id_mm}mm"
    if args.profile == "rod":
        od = args.od_mm * 1e-3
        i = math.pi * (od ** 4) / 64.0
        c = od / 2.0
        area = math.pi * (od ** 2) / 4.0
        return i, c, area, f"Dolu cubuk D={args.od_mm}mm"
    if args.profile == "rect_hollow":
        b = args.width_mm * 1e-3
        h = args.height_mm * 1e-3
        t = args.wall_mm * 1e-3
        bi = b - 2 * t
        hi = h - 2 * t
        if bi <= 0 or hi <= 0:
            raise ValueError("Et kalinligi (wall-mm) kesit olculerine gore cok buyuk.")
        i = (b * h ** 3 - bi * hi ** 3) / 12.0
        c = h / 2.0
        area = b * h - bi * hi
        return i, c, area, f"Kutu {args.width_mm}x{args.height_mm}x{args.wall_mm}mm"
    raise ValueError(f"Desteklenmeyen profil: {args.profile}")


def integrate_cantilever(y: np.ndarray, q: np.ndarray, tip_load_n: float, ei: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    """Ankastre kiris icin V(y), M(y), sehim delta(y) sayisal integrasyonu."""
    dy = y[1] - y[0]
    n = len(y)
    # Uc (y=L) noktasindan koke (y=0) kesme kuvveti
    v = np.zeros(n)
    v[-1] = tip_load_n
    for i in range(n - 2, -1, -1):
        v[i] = v[i + 1] + 0.5 * (q[i] + q[i + 1]) * dy
    # Egilme momenti M(y), M(L)=0
    m = np.zeros(n)
    for i in range(n - 2, -1, -1):
        m[i] = m[i + 1] + 0.5 * (v[i] + v[i + 1]) * dy
    # Egim ve sehim (koke ankastre: theta(0)=0, w(0)=0)
    curvature = m / ei
    theta = np.zeros(n)
    w = np.zeros(n)
    for i in range(1, n):
        theta[i] = theta[i - 1] + 0.5 * (curvature[i - 1] + curvature[i]) * dy
        w[i] = w[i - 1] + 0.5 * (theta[i - 1] + theta[i]) * dy
    return v, m, w


def main() -> None:
    ap = argparse.ArgumentParser(description="IHA statik yapisal yuk testi (spar / kol)")
    ap.add_argument("--case", choices=["wing_spar", "arm"], required=True)
    ap.add_argument("--mass", type=float, required=True, help="Toplam IHA kutlesi (kg)")
    ap.add_argument("--load-factor", type=float, default=3.5, help="Yuk faktoru n (G)")
    ap.add_argument("--length", type=float, required=True, help="Yarim kanat veya kol boyu (m)")
    ap.add_argument("--profile", choices=["tube", "rod", "rect_hollow"], default="tube")
    ap.add_argument("--od-mm", type=float, default=14.0)
    ap.add_argument("--id-mm", type=float, default=12.0)
    ap.add_argument("--width-mm", type=float, default=18.0)
    ap.add_argument("--height-mm", type=float, default=18.0)
    ap.add_argument("--wall-mm", type=float, default=2.0)
    ap.add_argument("--E-gpa", type=float, default=135.0, help="Elastisite modulu (GPa)")
    ap.add_argument("--yield-mpa", type=float, default=900.0, help="Akma/tasarim mukavemeti (MPa)")
    ap.add_argument("--dist", choices=["elliptic", "uniform"], default="elliptic")
    ap.add_argument("--n-motors", type=int, default=4)
    ap.add_argument("--tw-peak", type=float, default=2.2, help="Kol hesabi icin motor tepe T/W orani")
    ap.add_argument("--fos-target", type=float, default=2.0)
    ap.add_argument("--plot", type=Path, help="3 panelli PNG diyagram yolu")
    ap.add_argument("--json", type=Path, help="Rapor JSON yolu")
    args = ap.parse_args()

    i_m4, c_m, area_m2, profile_label = section_properties(args)
    e_pa = args.E_gpa * 1e9
    ei = e_pa * i_m4
    y = np.linspace(0.0, args.length, 401)
    tip_load_n = 0.0
    q = np.zeros_like(y)

    if args.case == "wing_spar":
        half_lift_n = 0.5 * args.mass * G * args.load_factor
        if args.dist == "elliptic":
            q0 = 4.0 * half_lift_n / (math.pi * args.length)
            q = q0 * np.sqrt(np.maximum(0.0, 1.0 - (y / args.length) ** 2))
        else:
            q = np.full_like(y, half_lift_n / args.length)
        total_case_load_n = half_lift_n
    else:
        # Multirotor tek kol uzerindeki maksimum dinamik itki
        tip_load_n = (args.mass * G / max(1, args.n_motors)) * args.tw_peak * args.load_factor
        total_case_load_n = tip_load_n

    v, m, w = integrate_cantilever(y, q, tip_load_n, ei)
    m_root_nm = float(m[0])
    v_root_n = float(v[0])
    sigma_max_mpa = (m_root_nm * c_m / i_m4) / 1e6
    defl_tip_mm = float(w[-1]) * 1e3
    defl_pct = 100.0 * float(w[-1]) / args.length
    fos = args.yield_mpa / sigma_max_mpa if sigma_max_mpa > 0 else float("inf")

    passed = (fos >= args.fos_target) and (defl_pct <= 5.0)
    warnings = []
    if fos < args.fos_target:
        warnings.append(f"Guvenlik katsayisi hedefin altinda (FoS={fos:.2f} < {args.fos_target:.2f}). Kesiti buyut veya daha guclu malzeme sec.")
    if defl_pct > 5.0:
        warnings.append(f"Uc sehim yuksek (%{defl_pct:.2f} boy > %5.0). Rijitligi (E*I) artir.")

    if args.plot:
        import matplotlib.pyplot as plt

        fig, axes = plt.subplots(3, 1, figsize=(8.2, 7.6), sharex=True)
        axes[0].plot(y * 1e3, v, color="#1f6feb", linewidth=2)
        axes[0].fill_between(y * 1e3, v, color="#1f6feb", alpha=0.12)
        axes[0].set_ylabel("Kesme V(y) [N]")
        axes[0].set_title(f"{args.case} | {profile_label} | FoS={fos:.2f} | Max gerilme={sigma_max_mpa:.1f} MPa [Analitik]")
        axes[0].grid(True, alpha=0.3)

        axes[1].plot(y * 1e3, m, color="#d97706", linewidth=2)
        axes[1].fill_between(y * 1e3, m, color="#d97706", alpha=0.12)
        axes[1].set_ylabel("Moment M(y) [N·m]")
        axes[1].grid(True, alpha=0.3)

        axes[2].plot(y * 1e3, w * 1e3, color="#059669", linewidth=2)
        axes[2].set_ylabel("Sehim δ(y) [mm]")
        axes[2].set_xlabel("Kokten mesafe y [mm]")
        axes[2].grid(True, alpha=0.3)

        plt.tight_layout()
        fig.savefig(args.plot, dpi=150)
        plt.close(fig)

    res: dict[str, Any] = {
        "tag": "[ANALITIK ON HESAP]",
        "case": args.case,
        "profile": profile_label,
        "length_m": args.length,
        "total_applied_load_n": round(total_case_load_n, 2),
        "area_mm2": round(area_m2 * 1e6, 2),
        "I_mm4": round(i_m4 * 1e12, 1),
        "root_shear_n": round(v_root_n, 2),
        "root_moment_nm": round(m_root_nm, 2),
        "max_bending_stress_mpa": round(sigma_max_mpa, 2),
        "yield_strength_mpa": args.yield_mpa,
        "fos": round(fos, 2),
        "fos_target": args.fos_target,
        "tip_deflection_mm": round(defl_tip_mm, 2),
        "tip_deflection_pct_span": round(defl_pct, 2),
        "status": "PASS" if passed else "FAIL",
        "warnings": warnings,
    }

    print(f"{res['tag']} {res['case']} | {res['profile']} | Durum: {res['status']}")
    print(f"  Kok momenti    : {res['root_moment_nm']:.2f} N·m | Kok kesme: {res['root_shear_n']:.2f} N")
    print(f"  Maks. gerilme  : {res['max_bending_stress_mpa']:.1f} MPa (limit {args.yield_mpa:.1f} MPa) -> FoS = {res['fos']:.2f}")
    print(f"  Uc sehimi      : {res['tip_deflection_mm']:.2f} mm (boyun %{res['tip_deflection_pct_span']:.2f})")
    for w_msg in warnings:
        print(f"  [UYARI] {w_msg}")

    if args.json:
        args.json.write_text(json.dumps(res, indent=2, ensure_ascii=False), encoding="utf-8")


if __name__ == "__main__":
    main()
