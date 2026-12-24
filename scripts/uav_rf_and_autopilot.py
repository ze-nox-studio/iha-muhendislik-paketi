#!/usr/bin/env python3
"""
[ANALITIK ON HESAP] IHA RF link butcesi (FSPL, Fresnel bolgesi, tahmini menzil)
ve baslangic ArduPilot/INAV .param sablon uretici.
"""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path
from typing import Any

# Tipik alici hassasiyetleri (dBm) - muhafazakar degerler
DEFAULT_RX_SENS_DBM = {
    "elrs_2400": -108.0,   # ELRS 2.4GHz 50-100Hz
    "elrs_915": -114.0,    # ELRS 915MHz 50Hz
    "sik_915": -112.0,     # SiK telemetri
    "sik_433": -112.0,     # SiK 433MHz
    "vtx_5800": -88.0,     # Analog 5.8GHz VTX
}

DEFAULT_FREQ_MHZ = {
    "elrs_2400": 2440.0,
    "elrs_915": 915.0,
    "sik_915": 915.0,
    "sik_433": 433.0,
    "vtx_5800": 5800.0,
}


def link_budget(
    link_type: str, tx_mw: float, tx_gain_dbi: float, rx_gain_dbi: float,
    target_km: float, fade_margin_db: float, cable_loss_db: float,
) -> dict[str, Any]:
    freq_mhz = DEFAULT_FREQ_MHZ[link_type]
    rx_sens_dbm = DEFAULT_RX_SENS_DBM[link_type]
    tx_dbm = 10.0 * math.log10(max(tx_mw, 0.1))
    # FSPL(dB) = 20*log10(d_km) + 20*log10(f_MHz) + 32.44
    fspl_target_db = 20.0 * math.log10(max(target_km, 0.001)) + 20.0 * math.log10(freq_mhz) + 32.44
    rx_power_dbm = tx_dbm + tx_gain_dbi + rx_gain_dbi - cable_loss_db - fspl_target_db
    actual_margin_db = rx_power_dbm - rx_sens_dbm

    max_allowed_fspl = tx_dbm + tx_gain_dbi + rx_gain_dbi - cable_loss_db - rx_sens_dbm - fade_margin_db
    est_max_km = 10.0 ** ((max_allowed_fspl - 20.0 * math.log10(freq_mhz) - 32.44) / 20.0)

    # 1. Fresnel bolgesi yaricapi (orta noktada, metre): r = 17.32 * sqrt(d_km / (4 * f_GHz))
    freq_ghz = freq_mhz / 1000.0
    fresnel_r_m = 17.32 * math.sqrt(max(target_km, 0.001) / (4.0 * freq_ghz))
    fresnel_60_m = 0.60 * fresnel_r_m

    return {
        "link_type": link_type,
        "freq_mhz": freq_mhz,
        "tx_mw": tx_mw,
        "tx_dbm": round(tx_dbm, 1),
        "fspl_at_target_db": round(fspl_target_db, 2),
        "rx_power_dbm": round(rx_power_dbm, 2),
        "rx_sens_dbm": rx_sens_dbm,
        "actual_margin_db": round(actual_margin_db, 2),
        "fade_margin_target_db": fade_margin_db,
        "est_max_los_km": round(est_max_km, 2),
        "fresnel_60pct_clearance_m": round(fresnel_60_m, 2),
        "status": "PASS" if actual_margin_db >= fade_margin_db else "REVIEW",
    }


def write_ardupilot_param(out_path: Path, platform: str, cells: int, cruise_ms: float, stall_ms: float) -> None:
    low_v = round(cells * 3.5, 2)
    crt_v = round(cells * 3.3, 2)
    lines = [
        f"# [BASLANGIC SABLONU] {platform} - {cells}S pil (UCUS ONCESI SAHADA DOGRULA)",
        f"BATT_MONITOR,4",
        f"BATT_LOW_VOLT,{low_v}",
        f"BATT_CRT_VOLT,{crt_v}",
        f"BATT_FS_LOW_ACT,2",
        f"BATT_FS_CRT_ACT,1",
        f"FS_THR_ENABLE,1",
        f"ARMING_CHECK,1",
        f"RTL_ALTITUDE,100" if platform == "fixed_wing" else "RTL_ALT,3000",
    ]
    if platform == "fixed_wing":
        lines += [
            f"TRIM_ARSPD_CM,{int(cruise_ms * 100)}",
            f"ARSPD_FBW_MIN,{int(max(stall_ms * 1.2, 8) * 100 / 100)}",
            f"ARSPD_FBW_MAX,{int(max(cruise_ms * 1.6, 22) * 100 / 100)}",
            "THR_MAX,100",
            "THR_MIN,0",
        ]
    else:
        lines += [
            "WPNAV_SPEED,800",
            "WPNAV_SPEED_UP,250",
            "WPNAV_SPEED_DN,150",
            "ANGLE_MAX,3500",
        ]
    out_path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def main() -> None:
    ap = argparse.ArgumentParser(description="IHA RF link butcesi ve ArduPilot .param uretici")
    ap.add_argument("--link", choices=sorted(DEFAULT_FREQ_MHZ), default="elrs_2400")
    ap.add_argument("--tx-mw", type=float, default=250.0)
    ap.add_argument("--tx-gain-dbi", type=float, default=2.0)
    ap.add_argument("--rx-gain-dbi", type=float, default=2.0)
    ap.add_argument("--cable-loss-db", type=float, default=1.5)
    ap.add_argument("--target-km", type=float, default=5.0)
    ap.add_argument("--fade-margin-db", type=float, default=12.0)
    ap.add_argument("--json", type=Path)
    ap.add_argument("--write-param", type=Path)
    ap.add_argument("--platform", choices=["fixed_wing", "multirotor"], default="fixed_wing")
    ap.add_argument("--cells", type=int, default=4)
    ap.add_argument("--cruise-ms", type=float, default=16.0)
    ap.add_argument("--stall-ms", type=float, default=9.0)
    args = ap.parse_args()

    res = link_budget(
        args.link, args.tx_mw, args.tx_gain_dbi, args.rx_gain_dbi,
        args.target_km, args.fade_margin_db, args.cable_loss_db,
    )
    print(f"[ANALITIK ON HESAP] RF Link: {res['link_type']} ({res['tx_mw']} mW) | Durum: {res['status']}")
    print(f"  {args.target_km:.1f} km'de FSPL : {res['fspl_at_target_db']} dB | Rx guc: {res['rx_power_dbm']} dBm (hassasiyet {res['rx_sens_dbm']} dBm)")
    print(f"  Link marji      : {res['actual_margin_db']} dB (hedef {res['fade_margin_target_db']} dB)")
    print(f"  Tahmini LOS max : {res['est_max_los_km']} km | %60 Fresnel acikligi: {res['fresnel_60pct_clearance_m']} m")

    if args.json:
        args.json.write_text(json.dumps(res, indent=2, ensure_ascii=False), encoding="utf-8")
    if args.write_param:
        write_ardupilot_param(args.write_param, args.platform, args.cells, args.cruise_ms, args.stall_ms)
        print(f"  ArduPilot param : {args.write_param}")


if __name__ == "__main__":
    main()
