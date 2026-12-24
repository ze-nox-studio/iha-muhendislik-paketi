#!/usr/bin/env python3
"""
AeroSandbox Vortex Lattice Method (VLM) / Analitik Prandtl Kaldirma Cizgisi kontrolu.

Durustluk ilkesi:
  - `aerosandbox` kurulu ve Python ortaminda sorunsuz cozuyorsa:
    `[GERCEK COZUCU]` etiketiyle gercek 3B VLM sonucu uretir (parazit CD0 analitik eklenir ve belirtilir).
  - Kurulu degilse veya cozum basarisizsa:
    Asla sahte VLM sonucu uretmez; `[ANALITIK ON HESAP]` etiketiyle
    Prandtl kaldirma cizgisi (Fourier serisi) + kuyruk katkili notr nokta / statik marj hesabi yapar.
"""
from __future__ import annotations

import argparse
import importlib.util
import json
import math
from pathlib import Path
from typing import Any

import numpy as np

G = 9.80665
R_AIR = 287.058
AIRFOIL_DIR = Path(__file__).resolve().parent.parent / "data" / "airfoils"


def isa_rho(alt_m: float) -> float:
    t0, p0, lapse = 288.15, 101325.0, 0.0065
    h = max(0.0, min(alt_m, 11000.0))
    t = t0 - lapse * h
    p = p0 * (t / t0) ** (G / (R_AIR * lapse))
    return p / (R_AIR * t)


def parse_naca4_params(name: str) -> tuple[float, float, float]:
    """Basit NACA 4-basamakli profil parametreleri: (alpha_L0_rad, cm0, cl_max_est)."""
    s = name.lower().replace(".dat", "").strip()
    if s.startswith("naca") and len(s) >= 8 and s[4:8].isdigit():
        m = int(s[4]) / 100.0
        p = int(s[5]) / 10.0 if int(s[5]) > 0 else 0.4
        t = int(s[6:8]) / 100.0
        # Ince profil teorisi yaklasimi: alpha_L0 ~ -1.8*m*pi rad? Daha dogru: ~ -2*m*(1 + (0.5-p)*0.8) / ...
        # NACA 2412: alpha_L0 ~ -2.1 deg, Cm0 ~ -0.05; NACA 4412: ~ -4.1 deg, Cm0 ~ -0.095
        alpha_l0_deg = -105.0 * m * (0.85 + 0.35 * p)
        cm0 = -2.4 * m * (0.75 + 0.5 * p)
        cl_max = 1.15 + 12.0 * m + 1.5 * t
        return math.radians(alpha_l0_deg), cm0, min(cl_max, 1.65)
    # Bilinen klasik profiller
    known = {
        "clarky": (math.radians(-3.5), -0.075, 1.42),
        "mh32": (math.radians(-2.2), -0.055, 1.32),
        "sd7037": (math.radians(-2.8), -0.068, 1.36),
        "e205": (math.radians(-2.6), -0.058, 1.35),
        "pw75": (math.radians(-0.8), 0.015, 1.15),
    }
    return known.get(s, (math.radians(-2.1), -0.05, 1.35))


def prandtl_lifting_line(
    span_m: float,
    root_chord_m: float,
    taper: float,
    washout_deg: float,
    airfoil_name: str,
    alpha_deg: float,
    n_harmonics: int = 15,
) -> tuple[float, float, float]:
    """
    Klasik Prandtl kaldirma cizgisi (tek harmonikler, simetrik kanat).
    Donus: (CL, CDi, oswald_e)
    """
    s_area = 0.5 * span_m * root_chord_m * (1.0 + taper)
    ar = (span_m * span_m) / s_area
    alpha_l0_rad, _, _ = parse_naca4_params(airfoil_name)
    a0 = 2.0 * math.pi  # ince profil egimi (1/rad)
    alpha_root = math.radians(alpha_deg)
    washout_rad = math.radians(washout_deg)

    # Yarim kanatta theta in (0, pi/2] (koke dogru pi/2, uca dogru 0)
    thetas = np.linspace(math.pi / (2.0 * n_harmonics + 2.0), math.pi / 2.0, n_harmonics)
    harmonics = np.array([2 * j + 1 for j in range(n_harmonics)], dtype=float)

    mat = np.zeros((n_harmonics, n_harmonics))
    rhs = np.zeros(n_harmonics)
    for i, th in enumerate(thetas):
        eta = math.cos(th)  # |y| / (b/2), ucta 1 kokte 0
        c = root_chord_m * (1.0 - (1.0 - taper) * eta)
        mu = (a0 * c) / (4.0 * span_m)
        alpha_geo = alpha_root - washout_rad * eta
        rhs[i] = alpha_geo - alpha_l0_rad
        s_th = math.sin(th)
        for j, n_val in enumerate(harmonics):
            mat[i, j] = math.sin(n_val * th) * ((s_th / mu) + n_val)

    coeffs = np.linalg.solve(mat, rhs)
    a1 = float(coeffs[0])
    cl = a1 * math.pi * ar
    delta = sum(float(n_val) * (float(coeffs[j]) / a1) ** 2 for j, n_val in enumerate(harmonics[1:], start=1)) if abs(a1) > 1e-9 else 0.0
    e_oswald = 1.0 / (1.0 + delta)
    cdi = (cl * cl) / (math.pi * ar * e_oswald)
    return cl, cdi, e_oswald


def run_analytical_fallback(
    args: argparse.Namespace,
    rho: float,
    area_m2: float,
    mac_m: float,
    ar: float,
    aerosandbox_available: bool,
    fallback_reason: str,
) -> dict[str, Any]:
    alphas = np.array([-4.0, -2.0, 0.0, 2.0, 4.0, 6.0, 8.0, 10.0])
    root_chord = 2.0 * args.chord / (1.0 + args.taper)
    _, cm0_w, cl_max_est = parse_naca4_params(args.airfoil)

    # Kuyruk katkili notr nokta (Raymer/Etkin yaklasimi)
    vh = (args.h_tail_area * args.h_tail_arm) / (area_m2 * mac_m)
    # 3B kanat egimi
    cl_m2, _, e_ref = prandtl_lifting_line(args.span, root_chord, args.taper, args.washout_deg, args.airfoil, 2.0)
    cl_p4, _, _ = prandtl_lifting_line(args.span, root_chord, args.taper, args.washout_deg, args.airfoil, 4.0)
    a_w = (cl_p4 - cl_m2) / math.radians(2.0)
    # Yatay kuyruk egimi (AR_ht ~ 4.2 varsayimi) ve downwash (de/da ~ 2*a_w/(pi*AR))
    ar_ht = 4.2
    a_t = (2.0 * math.pi * ar_ht) / (2.0 + math.sqrt(ar_ht * ar_ht + 4.0))
    deda = min(0.55, (2.0 * a_w) / (math.pi * ar))
    eta_t = 0.90
    x_ac_w_mac = 0.25
    x_np_mac = x_ac_w_mac + eta_t * vh * (a_t / max(a_w, 1.0)) * (1.0 - deda)
    cg_mac_pct = 100.0 * args.cg_x_mac
    np_mac_pct = 100.0 * x_np_mac
    static_margin_pct = np_mac_pct - cg_mac_pct

    # Hedef seyir CL
    weight_n = args.mass * G
    q_c = 0.5 * rho * args.cruise * args.cruise
    cl_target = weight_n / (q_c * area_m2)

    # Polar tarama
    polar = []
    for a in alphas:
        cl, cdi, e_val = prandtl_lifting_line(args.span, root_chord, args.taper, args.washout_deg, args.airfoil, float(a))
        cd = args.cd0 + cdi
        ld = cl / cd if cd > 0 else 0.0
        # CG etrafinda yunuslama momenti: Cm = Cm0_w + (x_cg - x_np) * (CL - CL0) (yaklasik trimsiz egri)
        cm = cm0_w + (args.cg_x_mac - x_np_mac) * cl
        polar.append({
            "alpha_deg": float(a),
            "cl": round(cl, 4),
            "cd": round(cd, 5),
            "cdi": round(cdi, 5),
            "ld": round(ld, 2),
            "cm": round(cm, 4),
            "oswald_e": round(e_val, 3),
        })

    cls_arr = np.array([p["cl"] for p in polar])
    cds_arr = np.array([p["cd"] for p in polar])
    cdis_arr = np.array([p["cdi"] for p in polar])
    cms_arr = np.array([p["cm"] for p in polar])
    lds_arr = np.array([p["ld"] for p in polar])

    cruise_alpha = float(np.interp(cl_target, cls_arr, alphas))
    cl_c, cdi_c, e_c = prandtl_lifting_line(args.span, root_chord, args.taper, args.washout_deg, args.airfoil, cruise_alpha)
    cd_c = args.cd0 + cdi_c
    ld_c = cl_c / cd_c if cd_c > 0 else 0.0
    cm_c = float(np.interp(cruise_alpha, alphas, cms_arr))

    warnings: list[str] = []
    if static_margin_pct < 6.0:
        warnings.append(f"Statik marj dusuk (%{static_margin_pct:.1f}); CG one alinmali veya yatay kuyruk buyutulmeli.")
    if static_margin_pct > 25.0:
        warnings.append(f"Statik marj asiri yuksek (%{static_margin_pct:.1f}); ucak fazla kararli/agir burunlu olabilir.")
    if cl_target > 0.85 * cl_max_est:
        warnings.append(f"Seyir CL ({cl_target:.2f}) profil CL_max tahminine ({cl_max_est:.2f}) cok yakin.")

    return {
        "tag": "[ANALITIK ON HESAP]",
        "solver_used": "prandtl_lifting_line_analytical",
        "aerosandbox_available": aerosandbox_available,
        "fallback_reason": fallback_reason,
        "airfoil": args.airfoil,
        "cruise_ms": args.cruise,
        "altitude_m": args.altitude,
        "rho_kg_m3": round(rho, 4),
        "wing_area_m2": round(area_m2, 4),
        "aspect_ratio": round(ar, 2),
        "mac_m": round(mac_m, 4),
        "vh_horizontal_tail_vol": round(vh, 3),
        "cruise_alpha_deg": round(cruise_alpha, 2),
        "cl_cruise": round(cl_c, 4),
        "cd_cruise": round(cd_c, 5),
        "cdi_cruise": round(cdi_c, 5),
        "cd0_used": args.cd0,
        "oswald_e": round(e_c, 3),
        "ld_cruise": round(ld_c, 2),
        "ld_max": round(float(np.max(lds_arr)), 2),
        "cm_cruise": round(cm_c, 4),
        "cl_alpha_per_rad": round(a_w, 3),
        "neutral_point_x_m": round(x_np_mac * mac_m, 4),
        "neutral_point_mac_pct": round(np_mac_pct, 1),
        "cg_x_m": round(args.cg_x_mac * mac_m, 4),
        "cg_mac_pct": round(cg_mac_pct, 1),
        "static_margin_pct": round(static_margin_pct, 1),
        "polar": polar,
        "warnings": warnings,
        "status": "PASS" if not warnings else "REVIEW",
    }


def run_aerosandbox_vlm(args: argparse.Namespace, rho: float, area_m2: float, mac_m: float, ar: float) -> dict[str, Any]:
    """Gercek AeroSandbox Vortex Lattice Method (VLM) analizi."""
    import aerosandbox as asb

    def load_airfoil(stem: str) -> asb.Airfoil:
        cand = AIRFOIL_DIR / (stem if stem.endswith(".dat") else f"{stem}.dat")
        if cand.exists():
            try:
                return asb.Airfoil(name=stem, coordinates=str(cand))
            except Exception:
                pass
        return asb.Airfoil(stem.replace(".dat", ""))

    root_chord = 2.0 * args.chord / (1.0 + args.taper)
    tip_chord = root_chord * args.taper
    main_af = load_airfoil(args.airfoil)
    tail_af = load_airfoil("naca0010")

    ht_span = math.sqrt(max(0.01, args.h_tail_area) * 4.2)
    ht_chord = args.h_tail_area / ht_span
    vt_span = math.sqrt(max(0.005, args.v_tail_area) * 2.2)
    vt_chord = args.v_tail_area / vt_span

    airplane = asb.Airplane(
        name="UAV_VLM",
        xyz_ref=[args.cg_x_mac * mac_m, 0.0, 0.0],
        s_ref=area_m2,
        c_ref=mac_m,
        b_ref=args.span,
        wings=[
            asb.Wing(
                name="Main Wing",
                symmetric=True,
                xsecs=[
                    asb.WingXSec(xyz_le=[0.0, 0.0, 0.0], chord=root_chord, twist=0.0, airfoil=main_af),
                    asb.WingXSec(
                        xyz_le=[0.25 * (root_chord - tip_chord), args.span / 2.0, 0.03 * args.span / 2.0],
                        chord=tip_chord,
                        twist=-args.washout_deg,
                        airfoil=main_af,
                    ),
                ],
            ),
            asb.Wing(
                name="Horizontal Tail",
                symmetric=True,
                xsecs=[
                    asb.WingXSec(xyz_le=[args.h_tail_arm, 0.0, 0.0], chord=ht_chord, twist=-1.0, airfoil=tail_af),
                    asb.WingXSec(xyz_le=[args.h_tail_arm, ht_span / 2.0, 0.0], chord=ht_chord * 0.85, twist=-1.0, airfoil=tail_af),
                ],
            ),
            asb.Wing(
                name="Vertical Tail",
                symmetric=False,
                xsecs=[
                    asb.WingXSec(xyz_le=[args.h_tail_arm, 0.0, 0.0], chord=vt_chord, twist=0.0, airfoil=tail_af),
                    asb.WingXSec(xyz_le=[args.h_tail_arm + 0.04, 0.0, vt_span], chord=vt_chord * 0.75, twist=0.0, airfoil=tail_af),
                ],
            ),
        ],
    )

    alphas = [-4.0, -2.0, 0.0, 2.0, 4.0, 6.0, 8.0, 10.0]
    polar = []
    x_np_vals = []
    cl_alphas = []

    for a in alphas:
        op_pt = asb.OperatingPoint(
            atmosphere=asb.Atmosphere(altitude=args.altitude),
            velocity=args.cruise,
            alpha=float(a),
            beta=0.0,
        )
        vlm = asb.VortexLatticeMethod(airplane=airplane, op_point=op_pt, spanwise_resolution=10, chordwise_resolution=4)
        res = vlm.run_with_stability_derivatives(alpha=True, beta=False, p=False, q=False, r=False)
        cl = float(res["CL"])
        cdi = float(res["CD"])
        cd_tot = cdi + args.cd0  # Parazit CD0 analitik olarak eklenir
        ld = cl / cd_tot if cd_tot > 0 else 0.0
        cm = float(res["Cm"])
        polar.append({
            "alpha_deg": float(a),
            "cl": round(cl, 4),
            "cd": round(cd_tot, 5),
            "cdi": round(cdi, 5),
            "ld": round(ld, 2),
            "cm": round(cm, 4),
        })
        if "x_np" in res and res["x_np"] is not None:
            x_np_vals.append(float(res["x_np"]))
        if "CLa" in res and res["CLa"] is not None:
            cl_alphas.append(float(res["CLa"]))

    cls_arr = np.array([p["cl"] for p in polar])
    cds_arr = np.array([p["cd"] for p in polar])
    cdis_arr = np.array([p["cdi"] for p in polar])
    cms_arr = np.array([p["cm"] for p in polar])
    lds_arr = np.array([p["ld"] for p in polar])

    weight_n = args.mass * G
    q_c = 0.5 * rho * args.cruise * args.cruise
    cl_target = weight_n / (q_c * area_m2)
    cruise_alpha = float(np.interp(cl_target, cls_arr, alphas))
    cl_c = float(np.interp(cruise_alpha, alphas, cls_arr))
    cdi_c = float(np.interp(cruise_alpha, alphas, cdis_arr))
    cd_c = args.cd0 + cdi_c
    ld_c = cl_c / cd_c if cd_c > 0 else 0.0
    cm_c = float(np.interp(cruise_alpha, alphas, cms_arr))
    e_c = (cl_c * cl_c) / (math.pi * ar * max(cdi_c, 1e-6))

    x_np_m = float(np.mean(x_np_vals)) if x_np_vals else float(args.cg_x_mac * mac_m - (cms_arr[-1] - cms_arr[0]) / max(cls_arr[-1] - cls_arr[0], 1e-4) * mac_m)
    np_mac_pct = 100.0 * x_np_m / mac_m
    cg_mac_pct = 100.0 * args.cg_x_mac
    static_margin_pct = np_mac_pct - cg_mac_pct
    cl_alpha = float(np.mean(cl_alphas)) if cl_alphas else float((cls_arr[-1] - cls_arr[0]) / math.radians(alphas[-1] - alphas[0]))

    warnings = []
    if static_margin_pct < 6.0:
        warnings.append(f"VLM statik marj dusuk (%{static_margin_pct:.1f}).")
    if static_margin_pct > 25.0:
        warnings.append(f"VLM statik marj yuksek (%{static_margin_pct:.1f}).")

    return {
        "tag": "[GERCEK COZUCU]",
        "solver_used": f"aerosandbox_vlm ({getattr(asb, '__version__', 'unknown')}) + analytical_cd0",
        "aerosandbox_available": True,
        "fallback_reason": None,
        "airfoil": args.airfoil,
        "cruise_ms": args.cruise,
        "altitude_m": args.altitude,
        "rho_kg_m3": round(rho, 4),
        "wing_area_m2": round(area_m2, 4),
        "aspect_ratio": round(ar, 2),
        "mac_m": round(mac_m, 4),
        "cruise_alpha_deg": round(cruise_alpha, 2),
        "cl_cruise": round(cl_c, 4),
        "cd_cruise": round(cd_c, 5),
        "cdi_cruise": round(cdi_c, 5),
        "cd0_used": args.cd0,
        "oswald_e": round(min(max(e_c, 0.3), 1.05), 3),
        "ld_cruise": round(ld_c, 2),
        "ld_max": round(float(np.max(lds_arr)), 2),
        "cm_cruise": round(cm_c, 4),
        "cl_alpha_per_rad": round(cl_alpha, 3),
        "neutral_point_x_m": round(x_np_m, 4),
        "neutral_point_mac_pct": round(np_mac_pct, 1),
        "cg_x_m": round(args.cg_x_mac * mac_m, 4),
        "cg_mac_pct": round(cg_mac_pct, 1),
        "static_margin_pct": round(static_margin_pct, 1),
        "polar": polar,
        "warnings": warnings,
        "status": "PASS" if not warnings else "REVIEW",
    }


def make_plot(res: dict[str, Any], plot_path: Path) -> None:
    import matplotlib.pyplot as plt

    plot_path.parent.mkdir(parents=True, exist_ok=True)
    pol = res["polar"]
    alphas = [p["alpha_deg"] for p in pol]
    cls = [p["cl"] for p in pol]
    cds = [p["cd"] for p in pol]
    lds = [p["ld"] for p in pol]
    cms = [p["cm"] for p in pol]

    fig, axes = plt.subplots(2, 2, figsize=(10.2, 7.2))
    axes[0, 0].plot(alphas, cls, "o-", color="#1f6feb", lw=2)
    axes[0, 0].axvline(res["cruise_alpha_deg"], color="#d97706", ls="--", label=f"Seyir α={res['cruise_alpha_deg']:.1f}°")
    axes[0, 0].set_title("CL - α Egrisi")
    axes[0, 0].set_xlabel("Hucum Acisi α (°)")
    axes[0, 0].set_ylabel("CL")
    axes[0, 0].grid(True, alpha=0.3)
    axes[0, 0].legend(fontsize=8)

    axes[0, 1].plot(cds, cls, "s-", color="#059669", lw=2)
    axes[0, 1].scatter([res["cd_cruise"]], [res["cl_cruise"]], color="#dc2626", s=70, zorder=8, label="Seyir")
    axes[0, 1].set_title("Surukleme Polari (CL - CD)")
    axes[0, 1].set_xlabel("CD (CD0 + CDi)")
    axes[0, 1].set_ylabel("CL")
    axes[0, 1].grid(True, alpha=0.3)
    axes[0, 1].legend(fontsize=8)

    axes[1, 0].plot(alphas, lds, "^-", color="#7c3aed", lw=2)
    axes[1, 0].axvline(res["cruise_alpha_deg"], color="#d97706", ls="--", label=f"L/D={res['ld_cruise']:.1f} (max {res['ld_max']:.1f})")
    axes[1, 0].set_title("Aerodinamik Verim (L/D - α)")
    axes[1, 0].set_xlabel("α (°)")
    axes[1, 0].set_ylabel("L/D")
    axes[1, 0].grid(True, alpha=0.3)
    axes[1, 0].legend(fontsize=8)

    axes[1, 1].plot(alphas, cms, "d-", color="#ea580c", lw=2)
    axes[1, 1].axhline(0.0, color="#64748b", ls=":")
    axes[1, 1].set_title(f"Yunuslama Momenti Cm (SM = %{res['static_margin_pct']:.1f})")
    axes[1, 1].set_xlabel("α (°)")
    axes[1, 1].set_ylabel("Cm (CG etrafinda)")
    axes[1, 1].grid(True, alpha=0.3)

    fig.suptitle(f"{res['tag']} {res['solver_used']} | {res['airfoil']} | NP=%{res['neutral_point_mac_pct']:.1f} MAC | CG=%{res['cg_mac_pct']:.1f} MAC", fontsize=10, fontweight="bold")
    plt.tight_layout()
    fig.savefig(plot_path, dpi=150)
    plt.close(fig)


def main() -> None:
    ap = argparse.ArgumentParser(description="AeroSandbox VLM veya Analitik Prandtl lifting-line kontrolu")
    ap.add_argument("--mass", type=float, required=True, help="AUW (kg)")
    ap.add_argument("--span", type=float, required=True, help="Kanat acikligi (m)")
    ap.add_argument("--chord", type=float, required=True, help="Ortalama veter (m)")
    ap.add_argument("--taper", type=float, default=0.72, help="Uc/kok veter orani")
    ap.add_argument("--washout-deg", type=float, default=2.5)
    ap.add_argument("--airfoil", default="naca2412")
    ap.add_argument("--cruise", type=float, default=18.0, help="Seyir hizi (m/s)")
    ap.add_argument("--altitude", type=float, default=100.0, help="Irtifa (m)")
    ap.add_argument("--cd0", type=float, default=0.032)
    ap.add_argument("--h-tail-area", type=float, default=0.068, help="Yatay kuyruk alani (m2)")
    ap.add_argument("--h-tail-arm", type=float, default=0.65, help="Kuyruk moment kolu (m)")
    ap.add_argument("--v-tail-area", type=float, default=0.036, help="Dikey kuyruk alani (m2)")
    ap.add_argument("--cg-x-mac", type=float, default=0.28, help="CG konumu (MAC orani, or. 0.28)")
    ap.add_argument("--plot", type=Path)
    ap.add_argument("--json", type=Path)
    args = ap.parse_args()

    rho = isa_rho(args.altitude)
    area_m2 = args.span * args.chord
    ar = args.span / args.chord
    root_c = 2.0 * args.chord / (1.0 + args.taper)
    lam = args.taper
    mac_m = (2.0 / 3.0) * root_c * (1.0 + lam + lam * lam) / (1.0 + lam)

    asb_avail = importlib.util.find_spec("aerosandbox") is not None
    if asb_avail:
        try:
            res = run_aerosandbox_vlm(args, rho, area_m2, mac_m, ar)
        except Exception as exc:
            res = run_analytical_fallback(args, rho, area_m2, mac_m, ar, True, f"aerosandbox VLM runtime error: {type(exc).__name__}: {exc}")
    else:
        res = run_analytical_fallback(args, rho, area_m2, mac_m, ar, False, "aerosandbox paket olarak kurulu degil")

    if args.plot:
        make_plot(res, args.plot)

    print(f"{res['tag']} Cozucu: {res['solver_used']} | Durum: {res['status']}")
    print(f"  Seyir α={res['cruise_alpha_deg']:.2f}° | CL={res['cl_cruise']:.3f} | CD={res['cd_cruise']:.4f} (CDi={res['cdi_cruise']:.4f}) | L/D={res['ld_cruise']:.2f} (max {res['ld_max']:.2f})")
    print(f"  Notr Nokta: %{res['neutral_point_mac_pct']:.1f} MAC | CG: %{res['cg_mac_pct']:.1f} MAC | Statik Marj: %{res['static_margin_pct']:.1f}")
    if res.get("fallback_reason"):
        print(f"  Not: {res['fallback_reason']}")
    for w in res["warnings"]:
        print(f"  [UYARI] {w}")

    if args.json:
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps(res, indent=2, ensure_ascii=False), encoding="utf-8")


if __name__ == "__main__":
    main()
