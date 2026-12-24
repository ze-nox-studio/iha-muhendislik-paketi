#!/usr/bin/env python3
"""
Turkiye SHGM IHA sinif kontrolu ve guvenlik marji ozeti.
Not: Bilgilendirme amaclidir; ucus oncesi guncel SHGM mevzuati ve NOTAM kontrol edilmelidir.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path


def classify_shgm(mass_kg: float) -> dict:
    if mass_kg < 0.5:
        cls = "IHA0 alti (< 500 g)"
        next_limit = 0.5
        note = "Genel kayit siniri altindadir; ticari/ozel ucus ve meskun mahal kurallarina dikkat edin."
    elif mass_kg < 4.0:
        cls = "IHA0 (500 g – 4 kg)"
        next_limit = 4.0
        note = "SHGM IHA kayit ve pilot ehliyeti (IHA0) gerekir. Yesil/kirmizi bolge iznine dikkat."
    elif mass_kg < 25.0:
        cls = "IHA1 (4 kg – 25 kg)"
        next_limit = 25.0
        note = "SHGM IHA1 kayit, ehliyet ve ucus izin surecleri uygulanir."
    elif mass_kg < 150.0:
        cls = "IHA2 (25 kg – 150 kg)"
        next_limit = 150.0
        note = "Agir IHA sinifi; ozel sertifikasyon ve ucus izni gerekir."
    else:
        cls = "IHA3 (>= 150 kg)"
        next_limit = None
        note = "En ust sinif; havacilik otoritesi ozel onayi zorunludur."

    margin_kg = round(next_limit - mass_kg, 3) if next_limit is not None else None
    return {
        "mass_kg": round(mass_kg, 3),
        "shgm_class": cls,
        "margin_to_next_class_kg": margin_kg,
        "max_agl_note": "Genel sivil gorsel gorus (VLOS) siniri genellikle 120 m AGL altidir; guncel SHGM/NOTAM kontrol edilmelidir.",
        "note": note,
        "warnings": [f"Ust sinifa sadece {margin_kg*1000:.0f} g kaldi! Ek yuk veya pil degisiminde sinif atlayabilir."]
        if (margin_kg is not None and margin_kg < 0.35)
        else [],
    }


def main() -> None:
    ap = argparse.ArgumentParser(description="Turkiye SHGM IHA sinif ve guvenlik marji kontrolu")
    ap.add_argument("--mass-kg", type=float, required=True)
    ap.add_argument("--json", type=Path)
    args = ap.parse_args()

    res = classify_shgm(args.mass_kg)
    print(f"[BILGILENDIRME] Kutle: {res['mass_kg']:.3f} kg -> {res['shgm_class']}")
    if res["margin_to_next_class_kg"] is not None:
        print(f"  Ust sinifa kalan marj: {res['margin_to_next_class_kg']*1000:.0f} g")
    print(f"  Not                  : {res['note']}")
    print(f"  Irtifa               : {res['max_agl_note']}")
    for w in res["warnings"]:
        print(f"  [UYARI] {w}")
    if args.json:
        args.json.write_text(json.dumps(res, indent=2, ensure_ascii=False), encoding="utf-8")


if __name__ == "__main__":
    main()
