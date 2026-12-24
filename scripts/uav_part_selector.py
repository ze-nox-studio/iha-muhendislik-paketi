#!/usr/bin/env python3
"""
[ANALITIK ON HESAP] 0'dan IHA icin otomatik COTS parca secici ve uyumluluk kontrol motoru.
- Katalogdan (data/uav_parts_catalog.json) motor, pervane, ESC, pil, FC ve aviyonik secer.
- Voltaj (S), akim (ESC %85 ve pil C-rate), T/W, kablo kesiti (AWG) ve konnektor (XT60/XT90) dogrular.
- Ciktisi iha-tasarim-ve-analiz/scripts/uav_sizing_and_parts.py ile dogrudan uyumlu JSON uretir.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any

CATALOG_PATH = Path(__file__).resolve().parent.parent / "data" / "uav_parts_catalog.json"


def pick_wire(current_a: float, wire_table: list[dict[str, Any]]) -> dict[str, Any]:
    for w in wire_table:
        if w["cont_a"] >= current_a * 1.15:
            return w
    return wire_table[-1]


def pick_prop(rec_in: int, props: list[dict[str, Any]]) -> dict[str, Any]:
    return min(props, key=lambda p: abs(p["diameter_in"] - rec_in))


def pick_esc(motor_max_a: float, cells: int, escs: list[dict[str, Any]]) -> dict[str, Any] | None:
    valid = [e for e in escs if e["cells_min"] <= cells <= e["cells_max"] and e["cont_a"] * 0.85 >= motor_max_a]
    if not valid:
        return None
    return min(valid, key=lambda e: (e["cont_a"], e["mass_g"]))


def pick_fc(platform: str, cells: int, tier: str, fcs: list[dict[str, Any]]) -> dict[str, Any] | None:
    valid = [f for f in fcs if f["platform"] in (platform, "both") and f["cells_max"] >= cells]
    if not valid:
        return None
    tier_order = {"economy": 0, "balanced": 1, "pro": 2}
    pref = tier_order.get(tier, 1)
    return min(valid, key=lambda f: (abs(tier_order.get(f["tier"], 1) - pref), f["mass_g"]))


def evaluate_combos(
    platform: str,
    n_motors: int,
    payload_g: float,
    frame_g: float,
    target_tw: float,
    target_min: float,
    tier: str,
    cells_filter: int | None,
    catalog: dict[str, Any],
) -> list[dict[str, Any]]:
    candidates: list[dict[str, Any]] = []
    av_mass_g = sum(a["mass_g"] for a in catalog["avionics_bundles"])
    misc_g = max(40.0, 0.06 * (payload_g + frame_g))

    for motor in catalog["motors"]:
        if motor["platform"] != platform:
            continue
        prop = pick_prop(motor["rec_prop_in"], catalog["props"])

        for bat in catalog["batteries"]:
            cells = bat["cells"]
            if cells_filter and cells != cells_filter:
                continue
            if not (motor["cells_min"] <= cells <= motor["cells_max"]):
                continue

            esc = pick_esc(motor["max_current_a"], cells, catalog["escs"])
            fc = pick_fc(platform, cells, tier, catalog["flight_controllers"])
            if not esc or not fc:
                continue

            # Toplam kutle (AUW)
            auw_g = (
                frame_g
                + payload_g
                + av_mass_g
                + misc_g
                + fc["mass_g"]
                + bat["mass_g"]
                + n_motors * (motor["mass_g"] + esc["mass_g"] + prop["mass_g"])
            )

            total_thrust_g = n_motors * motor["max_thrust_g"]
            tw = total_thrust_g / auw_g
            if tw < target_tw:
                continue

            # Tepe akim ve pil C-rate kontrolu
            peak_total_a = n_motors * motor["max_current_a"]
            bat_max_a = (bat["capacity_mah"] / 1000.0) * bat["c_rating"]
            # Multirotor'da gercek ucus anlik tepeyi sinirli gorur ama surekli uyumluluk tercih edilir
            c_margin = bat_max_a / peak_total_a if peak_total_a > 0 else 0.0

            # Hover / seyir guc tahmini
            v_nom = cells * 3.7
            usable_wh = v_nom * (bat["capacity_mah"] / 1000.0) * bat["usable_frac"]
            if platform == "multirotor":
                req_power_w = (auw_g / motor["hover_eff_g_w"]) + 8.0
            else:
                # Sabit kanat seyirde yaklasik %25-30 hover esdegeri (daha verimli L/D)
                req_power_w = (auw_g / (motor["hover_eff_g_w"] * 2.8)) + 8.0

            flight_min = (usable_wh / req_power_w) * 60.0 if req_power_w > 0 else 0.0

            # Kablo ve konnektor
            main_wire = pick_wire(min(peak_total_a, bat_max_a), catalog["wire_awg"])
            motor_wire = pick_wire(motor["max_current_a"], catalog["wire_awg"])
            connector = "XT90" if peak_total_a > 65 else bat["connector"]

            # Skor: sure hedefini tutturma + C marji + hafiflik + tier uyumu
            time_penalty = max(0.0, target_min - flight_min) * 3.5
            c_penalty = 0.0 if c_margin >= 1.0 else (1.0 - c_margin) * 40.0
            tier_bonus = -5.0 if motor["tier"] == tier else 0.0
            score = (auw_g / 100.0) + time_penalty + c_penalty + tier_bonus

            warnings = []
            if c_margin < 1.0:
                warnings.append(f"Pil surekli C-rate siniri ({bat_max_a:.0f}A) tam gaz tepe akiminin ({peak_total_a:.0f}A) altinda; gaz limiti veya yuksek C LiPo onerilir.")
            if flight_min < target_min:
                warnings.append(f"Tahmini sure ({flight_min:.1f} dk) hedefin ({target_min:.1f} dk) altinda.")

            candidates.append({
                "score": round(score, 2),
                "platform": platform,
                "n_motors": n_motors,
                "auw_g": round(auw_g, 1),
                "thrust_to_weight": round(tw, 2),
                "est_flight_min": round(flight_min, 1),
                "est_cruise_or_hover_w": round(req_power_w, 1),
                "peak_total_a": round(peak_total_a, 1),
                "battery_max_a": round(bat_max_a, 1),
                "c_margin": round(c_margin, 2),
                "motor": motor,
                "prop": prop,
                "esc": esc,
                "battery": bat,
                "flight_controller": fc,
                "main_wire_awg": main_wire["awg"],
                "motor_wire_awg": motor_wire["awg"],
                "connector": connector,
                "frame_g": frame_g,
                "payload_g": payload_g,
                "avionics_g": av_mass_g,
                "misc_g": round(misc_g, 1),
                "warnings": warnings,
            })

    candidates.sort(key=lambda c: c["score"])
    return candidates


def to_sizing_json(best: dict[str, Any], name: str) -> dict[str, Any]:
    """iha-tasarim-ve-analiz/scripts/uav_sizing_and_parts.py uyumlu girdi uretir."""
    m = best["motor"]
    e = best["esc"]
    p = best["prop"]
    b = best["battery"]
    fc = best["flight_controller"]
    n = best["n_motors"]
    v_nom = b["cells"] * 3.7
    hover_a_per_motor = max(0.5, (best["est_cruise_or_hover_w"] - 8.0) / (n * v_nom))
    return {
        "name": name,
        "platform": best["platform"],
        "n_motors": n,
        "motor_max_thrust_g": m["max_thrust_g"],
        "motor_max_current_a": m["max_current_a"],
        "motor_hover_current_a": round(hover_a_per_motor, 2),
        "esc_cont_current_a": e["cont_a"],
        "battery": {
            "cells": b["cells"],
            "cell_nominal_v": 3.7,
            "capacity_mah": b["capacity_mah"],
            "c_rating": b["c_rating"],
            "usable_fraction": b["usable_frac"],
        },
        "avionics_idle_w": 8.0,
        "parts": [
            {"name": "Govde / kanat yapisi", "qty": 1, "mass_g": best["frame_g"], "x_mm": 0, "y_mm": 0, "z_mm": 0},
            {"name": m["name"], "qty": n, "mass_g": m["mass_g"], "x_mm": 0, "y_mm": 0, "z_mm": 12},
            {"name": p["name"], "qty": n, "mass_g": p["mass_g"], "x_mm": 0, "y_mm": 0, "z_mm": 25},
            {"name": e["name"], "qty": n, "mass_g": e["mass_g"], "x_mm": 0, "y_mm": 0, "z_mm": 5},
            {"name": fc["name"], "qty": 1, "mass_g": fc["mass_g"], "x_mm": 0, "y_mm": 0, "z_mm": 18},
            {"name": b["name"], "qty": 1, "mass_g": b["mass_g"], "x_mm": 0, "y_mm": 0, "z_mm": -25},
            {"name": "GPS + ELRS + Telemetri + VTX", "qty": 1, "mass_g": best["avionics_g"], "x_mm": 30, "y_mm": 0, "z_mm": 35},
            {"name": "Faydali yuk (payload)", "qty": 1, "mass_g": best["payload_g"], "x_mm": 35, "y_mm": 0, "z_mm": -30},
            {"name": "Kablo + vida + baglanti", "qty": 1, "mass_g": best["misc_g"], "x_mm": 0, "y_mm": 0, "z_mm": 0},
        ],
    }


def main() -> None:
    ap = argparse.ArgumentParser(description="IHA otomatik parca secimi ve uyumluluk motoru")
    ap.add_argument("--platform", choices=["multirotor", "fixed_wing"], required=True)
    ap.add_argument("--n-motors", type=int, default=None)
    ap.add_argument("--payload-g", type=float, default=300.0)
    ap.add_argument("--frame-g", type=float, default=None)
    ap.add_argument("--target-tw", type=float, default=None)
    ap.add_argument("--target-min", type=float, default=20.0)
    ap.add_argument("--cells", type=int, default=None, help="Opsiyonel hucre sayisi filtresi (3/4/6)")
    ap.add_argument("--tier", choices=["economy", "balanced", "pro"], default="balanced")
    ap.add_argument("--top", type=int, default=3)
    ap.add_argument("--export-sizing-json", type=Path, help="En iyi secimi uav_sizing_and_parts.py JSON olarak kaydet")
    ap.add_argument("--name", default="Ozel_IHA")
    args = ap.parse_args()

    n_motors = args.n_motors or (4 if args.platform == "multirotor" else 1)
    frame_g = args.frame_g or (380.0 if args.platform == "multirotor" else 650.0)
    target_tw = args.target_tw or (2.0 if args.platform == "multirotor" else 0.55)

    catalog = json.loads(CATALOG_PATH.read_text(encoding="utf-8"))
    combos = evaluate_combos(
        args.platform, n_motors, args.payload_g, frame_g, target_tw, args.target_min, args.tier, args.cells, catalog
    )

    if not combos:
        print("UYARI: Verilen kisitlara uyan kombinasyon bulunamadi. target-tw veya payload-g degerini kontrol edin.")
        raise SystemExit(1)

    print(f"[ANALITIK ON HESAP] {args.platform} icin en iyi {min(args.top, len(combos))} parca kombinasyonu:")
    for idx, c in enumerate(combos[: args.top], start=1):
        print(f"\n#{idx}  AUW={c['auw_g']} g | T/W={c['thrust_to_weight']} | Sure~{c['est_flight_min']} dk | Guc~{c['est_cruise_or_hover_w']} W")
        print(f"    Motor x{c['n_motors']} : {c['motor']['name']} ({c['motor']['mount_mm']})")
        print(f"    Pervane   : {c['prop']['name']}")
        print(f"    ESC x{c['n_motors']}   : {c['esc']['name']}")
        print(f"    Pil       : {c['battery']['name']} ({c['connector']}, ana kablo {c['main_wire_awg']} AWG, motor {c['motor_wire_awg']} AWG)")
        print(f"    Ucus Kont.: {c['flight_controller']['name']} [{c['flight_controller']['firmware']}]")
        for w in c["warnings"]:
            print(f"    [UYARI] {w}")

    if args.export_sizing_json:
        sizing = to_sizing_json(combos[0], args.name)
        args.export_sizing_json.write_text(json.dumps(sizing, indent=2, ensure_ascii=False), encoding="utf-8")
        print(f"\nSecim #1 sizing JSON yazildi: {args.export_sizing_json}")


if __name__ == "__main__":
    main()
