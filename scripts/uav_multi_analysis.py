#!/usr/bin/env python3
"""
[ANALITIK ON HESAP] IHA cok disiplinli muhendislik analiz araci:
1. Boylamasina/yon stabilite: VH, VV ve tahmini statik marj (% MAC)
2. Yapisal dogal frekans (f1) vs pervane 1P/BPF titresim rezonans kontrolu
3. Guc kablosu direnci, gerilim dusumu (%) ve I^2*R isil kayip analizi
4. 2 panelli dogrulama grafigi (rezonans haritasi + kablo kayip egrisi)
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

import numpy as np

# Yaklasik bakir kablo direnci (ohm / metre, 20 C)
AWG_OHM_PER_M = {
    10: 0.00328,
    12: 0.00521,
    14: 0.00829,
    16: 0.01318,
    18: 0.02095,
    20: 0.03331,
}


def beam_first_freq_hz(
    e_gpa: float, rho: float, od_mm: float, id_mm: float, length_m: float, tip_mass_kg: float
) -> tuple[float, float, float]:
    od = od_mm * 1e-3
    id_ = id_mm * 1e-3
    i_m4 = math.pi * (od ** 4 - id_ ** 4) / 64.0
    area = math.pi * (od ** 2 - id_ ** 2) / 4.0
    m_beam = rho * area * length_m
    k_eff = 3.0 * (e_gpa * 1e9) * i_m4 / (length_m ** 3)
    # Rayleigh yaklasimi: m_eff = m_tip + 0.2357 * m_beam
    m_eff = tip_mass_kg + 0.2357 * m_beam
    f1 = (1.0 / (2.0 * math.pi)) * math.sqrt(k_eff / max(m_eff, 1e-6))
    return f1, k_eff, m_beam


def main() -> None:
    ap = argparse.ArgumentParser(description="IHA stabilite, titresim ve isil/elektriksel analiz")
    ap.add_argument("--mode", choices=["fixed_wing", "multirotor"], default="fixed_wing")
    # Stabilite (sabit kanat)
    ap.add_argument("--mac-mm", type=float, default=220.0)
    ap.add_argument("--cg-x-mm", type=float, default=62.0)
    ap.add_argument("--wing-area-m2", type=float, default=0.396)
    ap.add_argument("--span-m", type=float, default=1.8)
    ap.add_argument("--h-tail-area-m2", type=float, default=0.068)
    ap.add_argument("--h-tail-arm-m", type=float, default=0.65)
    ap.add_argument("--v-tail-area-m2", type=float, default=0.036)
    ap.add_argument("--v-tail-arm-m", type=float, default=0.65)
    # Titresim / dogal frekans
    ap.add_argument("--arm-len-m", type=float, default=0.9)
    ap.add_argument("--od-mm", type=float, default=14.0)
    ap.add_argument("--id-mm", type=float, default=12.0)
    ap.add_argument("--E-gpa", type=float, default=135.0)
    ap.add_argument("--rho-kgm3", type=float, default=1550.0)
    ap.add_argument("--tip-mass-kg", type=float, default=0.12)
    ap.add_argument("--rpm", type=float, default=7200.0)
    ap.add_argument("--blades", type=int, default=2)
    # Elektriksel / isil
    ap.add_argument("--current-a", type=float, default=28.0)
    ap.add_argument("--voltage-v", type=float, default=22.2)
    ap.add_argument("--wire-awg", type=int, default=14, choices=sorted(AWG_OHM_PER_M))
    ap.add_argument("--wire-len-m", type=float, default=0.45, help="Tek yon kablo uzunlugu (m)")
    # Ciktilar
    ap.add_argument("--plot", type=Path)
    ap.add_argument("--json", type=Path)
    args = ap.parse_args()

    warnings: list[str] = []

    # 1. Stabilite
    stability: dict[str, Any] = {}
    if args.mode == "fixed_wing":
        mac_m = args.mac_mm * 1e-3
        vh = (args.h_tail_area_m2 * args.h_tail_arm_m) / (args.wing_area_m2 * mac_m)
        vv = (args.v_tail_area_m2 * args.v_tail_arm_m) / (args.wing_area_m2 * args.span_m)
        cg_pct = 100.0 * args.cg_x_mm / args.mac_mm
        # Basit notr nokta tahmini: %25 AC + VH * 0.65 (tam yaklasik on tahmin)
        np_est_pct = 25.0 + min(22.0, vh * 30.0)
        static_margin_pct = np_est_pct - cg_pct
        stability = {
            "vh_horizontal_tail_vol": round(vh, 3),
            "vv_vertical_tail_vol": round(vv, 3),
            "cg_mac_pct": round(cg_pct, 1),
            "neutral_point_est_pct": round(np_est_pct, 1),
            "static_margin_est_pct": round(static_margin_pct, 1),
        }
        if not (0.35 <= vh <= 0.75):
            warnings.append(f"VH={vh:.2f} tipik 0.35-0.75 araliginin disinda.")
        if not (0.025 <= vv <= 0.065):
            warnings.append(f"VV={vv:.3f} tipik 0.025-0.065 araliginin disinda.")
        if static_margin_pct < 5.0:
            warnings.append(f"Statik marj cok dusuk (%{static_margin_pct:.1f}); CG one alinmali.")

    # 2. Titresim / Rezonans
    f1_hz, k_eff, m_beam = beam_first_freq_hz(
        args.E_gpa, args.rho_kgm3, args.od_mm, args.id_mm, args.arm_len_m, args.tip_mass_kg
    )
    f_1p_hz = args.rpm / 60.0
    f_bpf_hz = f_1p_hz * args.blades
    sep_1p_pct = 100.0 * abs(f1_hz - f_1p_hz) / max(f1_hz, 0.1)
    sep_bpf_pct = 100.0 * abs(f1_hz - f_bpf_hz) / max(f1_hz, 0.1)
    if sep_1p_pct < 15.0 or sep_bpf_pct < 15.0:
        warnings.append(
            f"Rezonans riski! f1={f1_hz:.1f} Hz, 1P={f_1p_hz:.1f} Hz (ayrim %{sep_1p_pct:.1f}), BPF={f_bpf_hz:.1f} Hz (ayrim %{sep_bpf_pct:.1f})."
        )

    # 3. Kablo gerilim dusumu ve I^2*R isil kayip (gidis-donus = 2 * L)
    r_total = 2.0 * args.wire_len_m * AWG_OHM_PER_M[args.wire_awg]
    v_drop = args.current_a * r_total
    v_drop_pct = 100.0 * v_drop / max(args.voltage_v, 0.1)
    p_loss_w = (args.current_a ** 2) * r_total
    if v_drop_pct > 3.0:
        warnings.append(f"Kablo gerilim dusumu yuksek (%{v_drop_pct:.2f} > %3.0); daha kalin AWG kullanin.")

    if args.plot:
        import matplotlib.pyplot as plt

        fig, axes = plt.subplots(1, 2, figsize=(10.5, 4.2))
        rpms = np.linspace(1000, max(args.rpm * 1.6, 10000), 120)
        axes[0].plot(rpms, rpms / 60.0, label="1P (pervane devir)", color="#1f6feb", lw=2)
        axes[0].plot(rpms, (rpms / 60.0) * args.blades, label=f"{args.blades}P (bicak gecis)", color="#ea580c", lw=2)
        axes[0].axhline(f1_hz, color="#dc2626", ls="--", label=f"Dogal f1={f1_hz:.1f} Hz")
        axes[0].axvline(args.rpm, color="#64748b", ls=":", label=f"Calisma {args.rpm:.0f} RPM")
        axes[0].set_title("Campbell / Rezonans Diyagrami [Analitik]")
        axes[0].set_xlabel("Motor devri (RPM)")
        axes[0].set_ylabel("Frekans (Hz)")
        axes[0].grid(True, alpha=0.3)
        axes[0].legend(fontsize=8)

        amps = np.linspace(0, max(args.current_a * 1.8, 40), 100)
        losses = (amps ** 2) * r_total
        axes[1].plot(amps, losses, color="#059669", lw=2, label=f"{args.wire_awg} AWG ({2*args.wire_len_m:.2f} m top.)")
        axes[1].axvline(args.current_a, color="#d97706", ls="--", label=f"{args.current_a:.0f} A -> {p_loss_w:.1f} W")
        axes[1].set_title("Kablo I²R Isil Kayip [Analitik]")
        axes[1].set_xlabel("Akim (A)")
        axes[1].set_ylabel("Isi kaybi (W)")
        axes[1].grid(True, alpha=0.3)
        axes[1].legend(fontsize=8)

        plt.tight_layout()
        fig.savefig(args.plot, dpi=150)
        plt.close(fig)

    res: dict[str, Any] = {
        "tag": "[ANALITIK ON HESAP]",
        "mode": args.mode,
        "stability": stability,
        "vibration": {
            "beam_mass_g": round(m_beam * 1000.0, 1),
            "bending_stiffness_n_m": round(k_eff, 1),
            "natural_freq_f1_hz": round(f1_hz, 2),
            "prop_1p_hz": round(f_1p_hz, 2),
            "prop_bpf_hz": round(f_bpf_hz, 2),
            "sep_from_1p_pct": round(sep_1p_pct, 1),
            "sep_from_bpf_pct": round(sep_bpf_pct, 1),
        },
        "electrical_thermal": {
            "wire_awg": args.wire_awg,
            "roundtrip_length_m": round(2.0 * args.wire_len_m, 2),
            "resistance_ohm": round(r_total, 5),
            "voltage_drop_v": round(v_drop, 3),
            "voltage_drop_pct": round(v_drop_pct, 2),
            "i2r_heat_loss_w": round(p_loss_w, 2),
        },
        "status": "PASS" if not warnings else "REVIEW",
        "warnings": warnings,
    }

    print(f"{res['tag']} Mod: {res['mode']} | Durum: {res['status']}")
    if stability:
        print(f"  Stabilite  : VH={stability['vh_horizontal_tail_vol']}, VV={stability['vv_vertical_tail_vol']}, CG=%{stability['cg_mac_pct']}, Statik Marj~%{stability['static_margin_est_pct']}")
    print(f"  Titresim   : f1={f1_hz:.2f} Hz | 1P={f_1p_hz:.1f} Hz (ayrim %{sep_1p_pct:.1f}) | BPF={f_bpf_hz:.1f} Hz (ayrim %{sep_bpf_pct:.1f})")
    print(f"  Elektrik   : {args.wire_awg} AWG | V_drop={v_drop:.3f} V (%{v_drop_pct:.2f}) | I2R kayip={p_loss_w:.2f} W")
    for w_msg in warnings:
        print(f"  [UYARI] {w_msg}")

    if args.json:
        args.json.write_text(json.dumps(res, indent=2, ensure_ascii=False), encoding="utf-8")


if __name__ == "__main__":
    main()
