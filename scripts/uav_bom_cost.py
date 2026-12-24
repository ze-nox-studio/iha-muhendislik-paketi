#!/usr/bin/env python3
"""
[TAHMINI REFERANS FIYAT] IHA parca maliyeti (BOM), yedek payi ve butce hesaplayici.
Guncel stok/fiyat icin satin almadan once distributor sayfasini kontrol edin.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

# Katalog ID bazli yaklasik USD referans birim fiyatlari (kaba planlama icin)
EST_UNIT_USD = {
    "mr_2207_1950": 18, "mr_2306_2400": 20, "mr_2806_1300": 26, "mr_3115_900": 42,
    "mr_4114_320": 58, "mr_5010_360": 18,
    "fw_2212_1000": 12, "fw_2814_1000": 24, "fw_3536_910": 28, "fw_3548_900": 35,
    "fw_4250_800": 44, "fw_2812_1115": 28, "fw_4108_620": 36, "fw_f90_1300": 29,
    "esc_30a": 14, "esc_45a": 22, "esc_60a": 32, "esc_80a": 48,
    "lipo_3s_2200": 22, "lipo_4s_1500": 26, "lipo_4s_4500": 52, "liion_4s2p_8400": 58,
    "lipo_6s_1300": 28, "lipo_6s_5000": 75, "liion_6s2p_8400": 85, "lipo_6s_10000": 120,
    "liion_4s6p_21000": 145, "liion_6s1p_p45b": 55,
    "fc_speedybee_f405": 65, "fc_matek_h743_slim": 78, "fc_pixhawk_6c": 185,
    "fc_speedybee_wing": 48, "fc_matek_h743_wing": 82, "fc_kakute_h743_wing": 88, "fc_matek_f405_wte": 55,
    "gps_m10": 26, "rc_elrs": 18, "tel_sik": 45, "vtx_basic": 38,
}


def main() -> None:
    ap = argparse.ArgumentParser(description="IHA BOM tahmini maliyet hesaplayici")
    ap.add_argument("--sizing-json", type=Path, help="uav_part_selector.py ciktisi JSON")
    ap.add_argument("--frame-usd", type=float, default=45.0, help="Govde/filament/karbon spar tahmini USD")
    ap.add_argument("--spares-pct", type=float, default=12.0, help="Yedek parca / kargo payi (%%)")
    ap.add_argument("--usd-try", type=float, default=None, help="Opsiyonel USD/TRY kuru")
    ap.add_argument("--catalog", type=Path, default=Path(__file__).resolve().parent.parent / "data" / "uav_parts_catalog.json")
    args = ap.parse_args()

    cat = json.loads(args.catalog.read_text(encoding="utf-8"))
    name_to_id = {}
    for grp in ("motors", "escs", "batteries", "flight_controllers", "avionics_bundles"):
        for item in cat.get(grp, []):
            name_to_id[item["name"]] = item["id"]

    print("[TAHMINI REFERANS FIYAT] Satin alma oncesi canli stok/fiyat kontrolu yapin.")
    if not args.sizing_json:
        print(f"Katalogda fiyatli parca sayisi: {len(EST_UNIT_USD)}")
        return

    cfg = json.loads(args.sizing_json.read_text(encoding="utf-8"))
    subtotal = 0.0
    for part in cfg["parts"]:
        nm = part["name"]
        qty = int(part.get("qty", 1))
        if nm in name_to_id and name_to_id[nm] in EST_UNIT_USD:
            unit = float(EST_UNIT_USD[name_to_id[nm]])
        elif "govde" in nm.lower() or "kanat" in nm.lower():
            unit = args.frame_usd
        elif "pervane" in nm.lower() or "apc" in nm.lower() or "carbon" in nm.lower() or "polycarbonate" in nm.lower() or "glass-nylon" in nm.lower():
            unit = 6.0
        elif "gps + elrs" in nm.lower():
            unit = float(EST_UNIT_USD["gps_m10"] + EST_UNIT_USD["rc_elrs"] + EST_UNIT_USD["tel_sik"] + EST_UNIT_USD["vtx_basic"])
        elif "kablo" in nm.lower():
            unit = 15.0
        else:
            unit = 0.0
        line_total = unit * qty
        subtotal += line_total
        print(f"  {qty}x {nm:<42} ~ ${unit:5.1f}  = ${line_total:6.1f}")

    spares = subtotal * (args.spares_pct / 100.0)
    grand = subtotal + spares
    print(f"  Ara toplam       : ${subtotal:.1f}")
    print(f"  Yedek/kargo (%{args.spares_pct:.0f}): ${spares:.1f}")
    print(f"  Tahmini TOPLAM   : ${grand:.1f}" + (f" (~ {grand * args.usd_try:,.0f} TL)" if args.usd_try else ""))


if __name__ == "__main__":
    main()
