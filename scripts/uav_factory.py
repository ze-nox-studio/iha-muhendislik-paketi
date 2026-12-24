#!/usr/bin/env python3
"""
TEK KOMUT IHA URETIM FABRIKASI (uav_factory.py).

Kullanim ornekleri:
  python uav_factory.py --brief "2 saat ucan 500 g tasiyan sabit kanat"
  python uav_factory.py --brief "30 dk ucan 1 kg tasiyan quadcopter"
  python uav_factory.py --brief "90 dk ucan 600 g tasiyan VTOL"
  python uav_factory.py --platform fixed_wing --payload-g 500 --endurance-min 120 --name KARTAL_FW

Not: Tum alt betikler C:\\Python314\\python.exe ve PYTHONSAFEPATH=1 ile calistirilir.
     Hatalar asla gizlenmez; reports/pipeline_status.json ve PROJE_DOSYASI.md icinde acikca raporlanir.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import re
import subprocess
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import Any

SKILL_DIR = Path(__file__).resolve().parent.parent
SCRIPTS_DIR = Path(__file__).resolve().parent
DATA_DIR = SKILL_DIR / "data"
REFS_DIR = SKILL_DIR / "references"
DEFAULT_OUT_ROOT = Path(r"C:\Users\ZENOX\.gemini\antigravity\scratch\UAV_PROJECTS")
PYTHON_EXE = r"C:\Python314\python.exe" if Path(r"C:\Python314\python.exe").exists() else sys.executable

# Batarya yaklasik boyut tablosu (mm: LxWxH)
BAT_DIMS_MM = {
    "lipo_3s_2200": "106x35x24",
    "lipo_4s_1500": "75x35x32",
    "lipo_4s_4500": "138x44x35",
    "liion_4s2p_8400": "148x44x44",
    "lipo_6s_1300": "76x36x42",
    "lipo_6s_5000": "155x48x46",
    "liion_6s2p_8400": "148x65x44",
    "lipo_6s_10000": "172x68x54",
    "liion_4s6p_21000": "140x110x58",
    "liion_6s1p_p45b": "132x46x46",
}


def file_uri(p: Path) -> str:
    return "file:///" + str(p.resolve()).replace("\\", "/")


def slugify(name: str) -> str:
    tr = str.maketrans("çğıöşüÇĞİÖŞÜ ", "cgiosuCGIOSU_")
    s = re.sub(r"[^A-Za-z0-9_-]+", "_", name.translate(tr)).strip("_")
    return s[:40] or "UAV_PROJE"


def parse_brief(brief: str) -> dict[str, Any]:
    """Dogal dil (TR/EN) gorev metninden temel parametreleri cikarir."""
    raw = brief.lower().replace("ı", "i").replace("İ", "i")
    parsed: dict[str, Any] = {}

    # Platform
    if any(k in raw for k in ["vtol", "quadplane", "quad-plane", "dikey kalkis", "dikey ini"]):
        parsed["platform"] = "vtol"
        parsed["n_motors"] = 5  # 2+2 kaldirma + 1 itici
    elif any(k in raw for k in ["octo", "okto", "8 motor", "sekiz"]):
        parsed["platform"] = "multirotor"
        parsed["n_motors"] = 8
    elif any(k in raw for k in ["hexa", "hekza", "6 motor", "alti motor"]):
        parsed["platform"] = "multirotor"
        parsed["n_motors"] = 6
    elif any(k in raw for k in ["quad", "multirotor", "drone", "dron", "cok rotor", "kopte"]):
        parsed["platform"] = "multirotor"
        parsed["n_motors"] = 4
    elif any(k in raw for k in ["sabit kanat", "fixed wing", "fixed_wing", "fixed-wing", "ucak", "kanatli", "plane", "glider"]):
        parsed["platform"] = "fixed_wing"
        parsed["n_motors"] = 1

    # Sure (saat / dk / min)
    endurance_min = 0.0
    m_hr = re.search(r"(\d+(?:[.,]\d+)?)\s*(?:saat|sa\.?|hours?|hrs?|h)\b", raw)
    if m_hr:
        endurance_min += float(m_hr.group(1).replace(",", ".")) * 60.0
    m_min = re.search(r"(\d+(?:[.,]\d+)?)\s*(?:dk\.?|dakika|minutes?|mins?|min)\b", raw)
    if m_min:
        endurance_min += float(m_min.group(1).replace(",", "."))
    if endurance_min > 0:
        parsed["endurance_min"] = endurance_min

    # Faydali yuk (kg / g)
    m_kg = re.search(r"(\d+(?:[.,]\d+)?)\s*(?:kg|kilo|kilogram)\b", raw)
    m_g = re.search(r"(\d+(?:[.,]\d+)?)\s*(?:gr|gram|g)\b", raw)
    if m_kg:
        parsed["payload_g"] = float(m_kg.group(1).replace(",", ".")) * 1000.0
    elif m_g:
        parsed["payload_g"] = float(m_g.group(1).replace(",", "."))

    # Ruzgar (m/s)
    m_wind = re.search(r"(\d+(?:[.,]\d+)?)\s*m/?s\b", raw)
    if m_wind:
        parsed["wind_ms"] = float(m_wind.group(1).replace(",", "."))

    # Irtifa (m)
    m_alt = re.search(r"(\d+(?:[.,]\d+)?)\s*(?:m|metre|meter)\s*(?:irtifa|rakim|yuksek|alt)", raw)
    if not m_alt:
        m_alt = re.search(r"(?:irtifa|rakim|altitude|alt)[:\s]*(\d+(?:[.,]\d+)?)\s*m?\b", raw)
    if m_alt:
        parsed["altitude_m"] = float(m_alt.group(1).replace(",", "."))

    # Tier
    if any(k in raw for k in ["ucuz", "ekonomik", "budget", "economy", "dusuk maliyet"]):
        parsed["tier"] = "economy"
    elif any(k in raw for k in ["pro", "profesyonel", "uzun menzil", "heavy", "agir", "premium"]):
        parsed["tier"] = "pro"

    return parsed


def run_step(
    name: str,
    script: Path,
    cmd_args: list[str],
    steps_log: list[dict[str, Any]],
    cwd: Path | None = None,
    timeout_s: int = 240,
) -> dict[str, Any]:
    if not script.exists():
        rec = {
            "step": name,
            "script": str(script),
            "status": "MISSING_SCRIPT",
            "returncode": None,
            "elapsed_s": 0.0,
            "stdout": "",
            "stderr": f"Betik bulunamadi: {script}",
            "cmd": "",
        }
        steps_log.append(rec)
        print(f"  [EKSIK] {name}: {script.name}")
        return rec

    cmd = [PYTHON_EXE, str(script)] + cmd_args
    env = os.environ.copy()
    env["PYTHONSAFEPATH"] = "1"
    env["PYTHONUTF8"] = "1"
    env["PYTHONIOENCODING"] = "utf-8"

    t0 = time.monotonic()
    try:
        proc = subprocess.run(
            cmd,
            cwd=str(cwd or SCRIPTS_DIR),
            env=env,
            capture_output=True,
            text=True,
            encoding="utf-8",
            errors="replace",
            timeout=timeout_s,
        )
        elapsed = round(time.monotonic() - t0, 2)
        status = "OK" if proc.returncode == 0 else "FAILED"
        rec = {
            "step": name,
            "script": str(script),
            "status": status,
            "returncode": proc.returncode,
            "elapsed_s": elapsed,
            "stdout": proc.stdout.strip(),
            "stderr": proc.stderr.strip(),
            "cmd": " ".join(cmd),
        }
    except subprocess.TimeoutExpired as exc:
        elapsed = round(time.monotonic() - t0, 2)
        rec = {
            "step": name,
            "script": str(script),
            "status": "TIMEOUT",
            "returncode": None,
            "elapsed_s": elapsed,
            "stdout": (exc.stdout or "") if isinstance(exc.stdout, str) else "",
            "stderr": f"Zaman asimi ({timeout_s} s)",
            "cmd": " ".join(cmd),
        }
    except Exception as exc:
        elapsed = round(time.monotonic() - t0, 2)
        rec = {
            "step": name,
            "script": str(script),
            "status": "ERROR",
            "returncode": None,
            "elapsed_s": elapsed,
            "stdout": "",
            "stderr": f"{type(exc).__name__}: {exc}",
            "cmd": " ".join(cmd),
        }

    steps_log.append(rec)
    badge = "OK" if rec["status"] == "OK" else rec["status"]
    print(f"  [{badge}] {name} ({rec['elapsed_s']:.2f}s)")
    if rec["status"] != "OK" and rec["stderr"]:
        first_err = rec["stderr"].splitlines()[-1][:200]
        print(f"         -> {first_err}")
    return rec


def load_json_safe(p: Path) -> dict[str, Any] | None:
    if p.exists() and p.stat().st_size > 0:
        try:
            return json.loads(p.read_text(encoding="utf-8"))
        except Exception:
            return None
    return None


def estimate_battery_dims(bat: dict[str, Any]) -> str:
    bid = bat.get("id", "")
    if bid in BAT_DIMS_MM:
        return BAT_DIMS_MM[bid]
    # Kaba hacim tahmini (~0.52 g/cm^3 -> ~1.92 cm^3/g, 2:1:0.75 oran)
    mass_g = float(bat.get("mass_g", 500.0))
    vol_mm3 = mass_g * 520.0
    h = max(24.0, (vol_mm3 / 6.0) ** (1.0 / 3.0))
    w = max(35.0, h * 1.4)
    l = max(75.0, vol_mm3 / (w * h))
    return f"{int(round(l))}x{int(round(w))}x{int(round(h))}"


def select_propulsion_and_config(
    platform: str,
    n_motors: int,
    payload_g: float,
    endurance_min: float,
    tier: str,
    cells_filter: int | None,
    name: str,
    reports_dir: Path,
    steps_log: list[dict[str, Any]],
) -> tuple[dict[str, Any], dict[str, Any]]:
    """
    uav_part_selector.py modulunu dogrudan / subprocess uzerinden kullanarak
    tutarli sizing_config.json ve secim meta-verisini uretir.
    """
    catalog = json.loads((DATA_DIR / "uav_parts_catalog.json").read_text(encoding="utf-8"))
    # Parca secici import edilerek skorlama tekrar kullanilir; CLI de kanit icin kosulur
    sys.path.insert(0, str(SCRIPTS_DIR))
    import uav_part_selector as ps  # noqa: E402

    if platform == "multirotor":
        frame_g = round(max(360.0, 210.0 + 0.45 * payload_g + 45.0 * max(0, n_motors - 4)), 1)
        cli_args = [
            "--platform", "multirotor",
            "--n-motors", str(n_motors),
            "--payload-g", str(payload_g),
            "--frame-g", str(frame_g),
            "--target-tw", "2.0",
            "--target-min", str(endurance_min),
            "--tier", tier,
            "--name", name,
            "--export-sizing-json", str(reports_dir / "sizing_config.json"),
        ]
        if cells_filter:
            cli_args += ["--cells", str(cells_filter)]
        run_step("part_selector", SCRIPTS_DIR / "uav_part_selector.py", cli_args, steps_log)

        combos = ps.evaluate_combos("multirotor", n_motors, payload_g, frame_g, 2.0, endurance_min, tier, cells_filter, catalog)
        if not combos:
            combos = ps.evaluate_combos("multirotor", n_motors, payload_g, frame_g, 1.8, endurance_min, tier, None, catalog)
        if not combos:
            raise RuntimeError("Multirotor icin uygun parca kombinasyonu bulunamadi.")
        best = combos[0]
        sizing = load_json_safe(reports_dir / "sizing_config.json") or ps.to_sizing_json(best, name)
        meta = {
            "mode": "multirotor",
            "frame_g": frame_g,
            "pusher": None,
            "lift": best,
            "primary": best,
            "battery": best["battery"],
            "fc": best["flight_controller"],
            "n_motors": n_motors,
            "n_servos": 0,
            "prop_in": float(best["prop"]["diameter_in"]),
            "motor_mount_mm": best["motor"]["mount_mm"],
            "peak_total_a": float(best["peak_total_a"]),
            "cont_current_a": round(max(12.0, best["est_cruise_or_hover_w"] / (best["battery"]["cells"] * 3.7)), 1),
            "connector": best["connector"],
            "main_wire_awg": int(best["main_wire_awg"]),
        }
        return sizing, meta

    if platform == "fixed_wing":
        frame_g = round(max(650.0, 380.0 + 0.55 * payload_g + 2.2 * endurance_min), 1)
        cli_args = [
            "--platform", "fixed_wing",
            "--n-motors", "1",
            "--payload-g", str(payload_g),
            "--frame-g", str(frame_g),
            "--target-tw", "0.50",
            "--target-min", str(endurance_min),
            "--tier", tier,
            "--name", name,
            "--export-sizing-json", str(reports_dir / "sizing_config.json"),
        ]
        if cells_filter:
            cli_args += ["--cells", str(cells_filter)]
        run_step("part_selector", SCRIPTS_DIR / "uav_part_selector.py", cli_args, steps_log)

        combos = ps.evaluate_combos("fixed_wing", 1, payload_g, frame_g, 0.50, endurance_min, tier, cells_filter, catalog)
        if not combos:
            combos = ps.evaluate_combos("fixed_wing", 1, payload_g, frame_g, 0.40, endurance_min, tier, None, catalog)
        if not combos:
            raise RuntimeError("Sabit kanat icin uygun parca kombinasyonu bulunamadi.")
        best = combos[0]
        sizing = load_json_safe(reports_dir / "sizing_config.json") or ps.to_sizing_json(best, name)
        meta = {
            "mode": "fixed_wing",
            "frame_g": frame_g,
            "pusher": best,
            "lift": None,
            "primary": best,
            "battery": best["battery"],
            "fc": best["flight_controller"],
            "n_motors": 1,
            "n_servos": 4,
            "prop_in": float(best["prop"]["diameter_in"]),
            "motor_mount_mm": best["motor"]["mount_mm"],
            "peak_total_a": float(best["peak_total_a"]),
            "cont_current_a": round(max(8.0, best["est_cruise_or_hover_w"] / (best["battery"]["cells"] * 3.7)), 1),
            "connector": best["connector"],
            "main_wire_awg": int(best["main_wire_awg"]),
        }
        return sizing, meta

    # VTOL (2+2 QuadPlane + 1 itici): Iticiyi fixed_wing, 4 kaldirmayi multirotor seciminden sentezle
    frame_g = round(max(1050.0, 620.0 + 0.65 * payload_g + 2.4 * endurance_min), 1)
    # 1) Itici (cruise) secimi
    pusher_json = reports_dir / "selector_vtol_pusher.json"
    cli_p = [
        "--platform", "fixed_wing",
        "--n-motors", "1",
        "--payload-g", str(round(payload_g + 380.0, 1)),  # 4x dikey motor/ESC/pervane yaklasik ek kutlesi
        "--frame-g", str(frame_g),
        "--target-tw", "0.45",
        "--target-min", str(endurance_min),
        "--tier", tier,
        "--name", f"{name}_pusher",
        "--export-sizing-json", str(pusher_json),
    ]
    if cells_filter:
        cli_p += ["--cells", str(cells_filter)]
    run_step("part_selector_vtol_pusher", SCRIPTS_DIR / "uav_part_selector.py", cli_p, steps_log)

    p_combos = ps.evaluate_combos("fixed_wing", 1, payload_g + 380.0, frame_g, 0.45, endurance_min, tier, cells_filter, catalog)
    if not p_combos:
        p_combos = ps.evaluate_combos("fixed_wing", 1, payload_g + 380.0, frame_g, 0.35, endurance_min, tier, None, catalog)
    if not p_combos:
        raise RuntimeError("VTOL itici motor kombinasyonu bulunamadi.")
    pusher = p_combos[0]
    cells = int(pusher["battery"]["cells"])

    # 2) 4x dikey kaldirma motoru (ayni voltaj S hucresi ile)
    lift_json = reports_dir / "selector_vtol_lift.json"
    # Kaldirma motorlarinin kaldiracagi toplam govde+itici+pil+payload
    lift_equiv_frame = round(frame_g + pusher["motor"]["mass_g"] + pusher["esc"]["mass_g"] + pusher["prop"]["mass_g"] + pusher["battery"]["mass_g"], 1)
    cli_l = [
        "--platform", "multirotor",
        "--n-motors", "4",
        "--payload-g", str(payload_g),
        "--frame-g", str(max(450.0, frame_g * 0.85)),
        "--target-tw", "1.6",
        "--target-min", "15",
        "--cells", str(cells),
        "--tier", tier,
        "--name", f"{name}_lift",
        "--export-sizing-json", str(lift_json),
    ]
    run_step("part_selector_vtol_lift", SCRIPTS_DIR / "uav_part_selector.py", cli_l, steps_log)

    l_combos = ps.evaluate_combos("multirotor", 4, payload_g, lift_equiv_frame - pusher["battery"]["mass_g"], 1.55, 8.0, tier, cells, catalog)
    if not l_combos:
        # Daha genis T/W ile tekrar dene
        l_combos = ps.evaluate_combos("multirotor", 4, payload_g, frame_g, 1.35, 5.0, tier, cells, catalog)
    if not l_combos:
        raise RuntimeError("VTOL kaldirma motor kombinasyonu bulunamadi.")
    lift = l_combos[0]
    # Lift secimi motor/esc/prop'u ayni cells ve gercek VTOL AUW uzerinden sec
    # Motor kutleleri
    pm, pe, pp = pusher["motor"], pusher["esc"], pusher["prop"]
    lm, le, lp = lift["motor"], lift["esc"], lift["prop"]
    bat = pusher["battery"]
    fc = pusher["flight_controller"]
    av_g = sum(a["mass_g"] for a in catalog["avionics_bundles"])
    misc_g = round(max(65.0, 0.06 * (payload_g + frame_g)), 1)

    total_parts = [
        {"name": "VTOL Govde / kanat / boom yapisi", "qty": 1, "mass_g": frame_g, "x_mm": 0, "y_mm": 0, "z_mm": 0},
        {"name": pm["name"], "qty": 1, "mass_g": pm["mass_g"], "x_mm": -180, "y_mm": 0, "z_mm": 20},
        {"name": pp["name"], "qty": 1, "mass_g": pp["mass_g"], "x_mm": -205, "y_mm": 0, "z_mm": 20},
        {"name": pe["name"], "qty": 1, "mass_g": pe["mass_g"], "x_mm": -80, "y_mm": 0, "z_mm": 5},
        {"name": lm["name"], "role": "VTOL Lift", "qty": 4, "mass_g": lm["mass_g"], "x_mm": 0, "y_mm": 0, "z_mm": 35},
        {"name": lp["name"], "role": "VTOL Lift", "qty": 4, "mass_g": lp["mass_g"], "x_mm": 0, "y_mm": 0, "z_mm": 50},
        {"name": le["name"], "role": "VTOL Lift", "qty": 4, "mass_g": le["mass_g"], "x_mm": 0, "y_mm": 0, "z_mm": 18},
        {"name": fc["name"], "qty": 1, "mass_g": fc["mass_g"], "x_mm": 10, "y_mm": 0, "z_mm": 15},
        {"name": bat["name"], "qty": 1, "mass_g": bat["mass_g"], "x_mm": 20, "y_mm": 0, "z_mm": -10},
        {"name": "GPS + ELRS + Telemetri + VTX", "qty": 1, "mass_g": av_g, "x_mm": 40, "y_mm": 0, "z_mm": 35},
        {"name": "Faydali yuk (payload)", "qty": 1, "mass_g": payload_g, "x_mm": 50, "y_mm": 0, "z_mm": -20},
        {"name": "Kablo + vida + baglanti", "qty": 1, "mass_g": misc_g, "x_mm": 0, "y_mm": 0, "z_mm": 0},
    ]
    vtol_auw_g = sum(p["qty"] * p["mass_g"] for p in total_parts)
    v_nom = cells * 3.7
    cruise_a = max(1.5, (pusher["est_cruise_or_hover_w"] * 1.15 - 8.0) / v_nom)
    # Peak akim: gecis aninda itici %50 + 4 kaldirma %75 (muhafazakar PCB/pil tasarim akimi)
    peak_total_a = max(4.0 * lm["max_current_a"], 0.75 * 4.0 * lm["max_current_a"] + 0.5 * pm["max_current_a"])
    main_wire = ps.pick_wire(peak_total_a, catalog["wire_awg"])
    connector = "XT90" if peak_total_a > 65 else bat["connector"]

    sizing = {
        "name": name,
        "platform": "vtol",
        "n_motors": 1,  # uav_sizing_and_parts.py seyir/itici itki kontrolu icin (dikey lift ayrica raporda)
        "vtol_lift_n_motors": 4,
        "vtol_lift_max_thrust_g": lm["max_thrust_g"],
        "vtol_lift_tw": round((4.0 * lm["max_thrust_g"]) / vtol_auw_g, 2),
        "motor_max_thrust_g": pm["max_thrust_g"],
        "motor_max_current_a": pm["max_current_a"],
        "motor_hover_current_a": round(cruise_a, 2),
        "esc_cont_current_a": pe["cont_a"],
        "battery": {
            "cells": cells,
            "cell_nominal_v": 3.7,
            "capacity_mah": bat["capacity_mah"],
            "c_rating": bat["c_rating"],
            "usable_fraction": bat["usable_frac"],
        },
        "avionics_idle_w": 9.0,
        "parts": total_parts,
    }
    (reports_dir / "sizing_config.json").write_text(json.dumps(sizing, indent=2, ensure_ascii=False), encoding="utf-8")

    meta = {
        "mode": "vtol",
        "frame_g": frame_g,
        "pusher": pusher,
        "lift": lift,
        "primary": pusher,
        "battery": bat,
        "fc": fc,
        "n_motors": 5,
        "n_servos": 4,
        "prop_in": float(pp["diameter_in"]),
        "lift_prop_in": float(lp["diameter_in"]),
        "motor_mount_mm": pm["mount_mm"],
        "lift_mount_mm": lm["mount_mm"],
        "peak_total_a": round(peak_total_a, 1),
        "cont_current_a": round(cruise_a + 1.0, 1),
        "connector": connector,
        "main_wire_awg": int(main_wire["awg"]),
        "vtol_lift_tw": round((4.0 * lm["max_thrust_g"]) / vtol_auw_g, 2),
        "vtol_auw_g": round(vtol_auw_g, 1),
    }
    return sizing, meta


def status_badge(s: str | None) -> str:
    if not s:
        return "BELIRSIZ"
    u = s.upper()
    if u in ("PASS", "OK", "TRUE"):
        return "PASS"
    if u in ("REVIEW", "WARN"):
        return "REVIEW"
    if u in ("FAIL", "FAILED", "ERROR", "TIMEOUT", "MISSING_SCRIPT"):
        return u
    return s


def estimate_rpm_from_motor(motor_name: str, v_nom: float, throttle_frac: float) -> int:
    m = re.search(r"(\d{3,4})\s*kv", motor_name, re.IGNORECASE)
    if m:
        kv = float(m.group(1))
        return int(max(1800, min(22000, round(kv * v_nom * throttle_frac, -2))))
    return 6500


def write_project_dossier(
    out_dir: Path,
    spec: dict[str, Any],
    brief_text: str,
    steps_log: list[dict[str, Any]],
    results: dict[str, Any],
    bom_stdout: str,
    target_endurance_min: float,
) -> Path:
    doc_path = out_dir / "PROJE_DOSYASI.md"
    sizing = results.get("sizing") or {}
    matching = results.get("matching") or {}
    wind_aero = results.get("wind_aero") or {}
    perf = results.get("flight_perf") or {}
    vlm = results.get("vlm") or {}
    fea = results.get("static_fea") or {}
    multi = results.get("multi_analysis") or {}
    rf = results.get("rf_link") or {}
    shgm = results.get("shgm") or {}
    cad = results.get("cad") or {}
    pcb = results.get("pcb") or {}

    mode = spec["platform"]
    mass_kg = spec["mass_kg"]
    failed_steps = [s for s in steps_log if s["status"] != "OK"]

    lines: list[str] = [
        f"# {spec['name']} — Mühendislik ve Üretim Proje Dosyası",
        "",
        f"> Oluşturulma: `{datetime.now().strftime('%Y-%m-%d %H:%M:%S')}` | Platform: **`{mode}`** | Üretici: `uav_factory.py`",
        f"> Görev Özeti: _{brief_text or 'CLI bayraklariyla tanimlandi'}_",
        "",
    ]

    if failed_steps:
        lines += [
            "## Hata / Eksik Adım Özeti (Gizlenmemiş Rapor)",
            "",
            "| Adım | Durum | Detay |",
            "|---|---|---|",
        ]
        for fs in failed_steps:
            msg = (fs["stderr"] or fs["stdout"] or "—").splitlines()[-1][:160].replace("|", "/")
            lines.append(f"| `{fs['step']}` | **{fs['status']}** | {msg} |")
        lines.append("")

    # GO / NO-GO tablosu
    bat_max_a = spec.get("battery_max_a")
    peak_a = float(spec.get("peak_current_a", 0.0))
    c_rate_over = bool(bat_max_a is not None and peak_a > float(bat_max_a))

    lines += [
        "## GO / NO-GO Mühendislik Doğrulama Tablosu",
        "",
        "| Kontrol | Yöntem Etiketi | Sonuç / Değer | Durum |",
        "|---|---|---|---|",
    ]
    sizing_st = status_badge(sizing.get("status"))
    if c_rate_over and sizing_st == "PASS":
        sizing_st = "REVIEW"
    c_note = f", I_pk={peak_a:.0f}A/{float(bat_max_a):.1f}A" if bat_max_a is not None else ""
    lines.append(f"| Kütle / CG / Güç Uyumu | `[ANALITIK ON HESAP]` | AUW={sizing.get('total_mass_g', '?')} g, T/W={sizing.get('propulsion', {}).get('thrust_to_weight', '?')}{c_note} | **{sizing_st}** |")

    if mode in ("fixed_wing", "vtol"):
        if matching:
            lines.append(f"| Raymer/Sadraey Eşleşme | `[ANALITIK ON HESAP]` | W/S={matching.get('design_point_ws')} N/m², S={matching.get('wing_area_m2')} m², b={matching.get('wingspan_m')} m | **{status_badge(matching.get('status'))}** |")
        if mode == "vtol":
            ltw = spec.get("vtol_lift_tw", 0.0)
            lines.append(f"| VTOL Dikey Kaldırma T/W | `[ANALITIK ON HESAP]` | 4× Lift T/W={ltw} (hedef >= 1.55) | **{'PASS' if ltw >= 1.55 else 'REVIEW'}** |")
        if vlm:
            vlm_tag = vlm.get("tag", "[ANALITIK ON HESAP]")
            lines.append(f"| Aero / VLM ({vlm.get('solver_used', '?')}) | `{vlm_tag}` | L/D={vlm.get('ld_cruise')}, NP=%{vlm.get('neutral_point_mac_pct')}, SM=%{vlm.get('static_margin_pct')} | **{status_badge(vlm.get('status'))}** |")

    if wind_aero:
        lines.append(f"| Rüzgar & Atmosfer ({spec['wind_ms']} m/s @ {spec['altitude_m']} m) | `[ANALITIK ON HESAP]` | Durum detayları aşağıda | **{status_badge(wind_aero.get('status'))}** |")

    if perf:
        est_end = perf.get("endurance_calm_min") if mode in ("fixed_wing", "vtol") else perf.get("endurance_hover_calm_min")
        est_status = "PASS" if (est_end or 0) >= target_endurance_min * 0.90 else "REVIEW"
        lines.append(f"| Uçuş Süresi (Hedef {target_endurance_min:.0f} dk) | `[ANALITIK ON HESAP]` | Tahmini={est_end} dk, Menzil={perf.get('range_calm_km')} km, Wh/km={perf.get('wh_per_km_calm')} | **{est_status}** |")

    if fea:
        lines.append(f"| Statik Yapısal ({fea.get('case', '?')}) | `[ANALITIK ON HESAP]` | FoS={fea.get('fos')}, Sehim=%{fea.get('tip_deflection_pct_span')} | **{status_badge(fea.get('status'))}** |")
    if multi:
        v = multi.get("vibration", {})
        el = multi.get("electrical_thermal", {})
        lines.append(f"| Stabilite / Titreşim / I²R | `[ANALITIK ON HESAP]` | f1={v.get('natural_freq_f1_hz')} Hz, V_drop=%{el.get('voltage_drop_pct')}, Kayıp={el.get('i2r_heat_loss_w')} W | **{status_badge(multi.get('status'))}** |")
    if rf:
        lines.append(f"| RF Link (ELRS 2.4GHz) | `[ANALITIK ON HESAP]` | Marj={rf.get('actual_margin_db')} dB, LOS={rf.get('est_max_los_km')} km | **{status_badge(rf.get('status'))}** |")
    if shgm:
        lines.append(f"| SHGM Sınıf Kontrolü | `[BILGILENDIRME]` | {shgm.get('shgm_class')} (üst sınıfa {shgm.get('margin_to_next_class_kg')} kg) | **INFO** |")

    if cad:
        wt_ok = all(p.get("watertight", False) for p in cad.get("parts", [])) if cad.get("parts") else False
        clr_ok = bool(cad.get("clearances", {}).get("all_ok", False))
        gmsh_tag = "[GERCEK COZUCU]" if cad.get("gmsh_mesh") else "[ANALITIK ON HESAP]"
        lines.append(f"| 3B CAD & Parça Çakışma | `{gmsh_tag}` | Watertight={wt_ok}, Clearances={clr_ok}, Baskı kütlesi={cad.get('total_printed_mass_g')} g | **{status_badge(cad.get('status'))}** |")
    elif any(s["step"] == "cad" and s["status"] == "SKIPPED" for s in steps_log):
        lines.append("| 3B CAD & Parça Çakışma | — | `--skip-cad` ile atlandı | **SKIPPED** |")
    else:
        lines.append("| 3B CAD & Parça Çakışma | — | Çalıştırılmadı veya hata verdi | **MISSING/FAIL** |")

    if pcb:
        ipc = pcb.get("ipc2152", {})
        kc = pcb.get("kicad_cli", {})
        erc_run = bool(kc.get("erc_run"))
        drc_run = bool(kc.get("drc_run"))
        erc_e = int(kc.get("erc_errors") or 0)
        erc_w = int(kc.get("erc_warnings") or 0)
        drc_e = int(kc.get("drc_errors") or 0)
        drc_w = int(kc.get("drc_warnings") or 0)
        unconn = int(kc.get("drc_unconnected") or 0)
        pcb_tag = "[GERCEK COZUCU]" if (erc_run or drc_run) else "[ANALITIK ON HESAP]"
        if erc_run or drc_run:
            erc_txt = f"{erc_e}e/{erc_w}w" if erc_run else "calismadi"
            drc_txt = f"{drc_e}e/{drc_w}w/{unconn}u" if drc_run else "calismadi"
            kc_txt = f"ERC={erc_txt}, DRC={drc_txt}"
            if erc_e > 0 or drc_e > 0:
                pcb_st = "FAIL"
            elif unconn > 0 or erc_w > 0 or drc_w > 0:
                pcb_st = "REVIEW"
            else:
                pcb_st = "PASS"
        else:
            kc_txt = "kicad-cli bekleniyor"
            pcb_st = "REVIEW"
        lines.append(f"| Güç Dağıtım PCB (IPC-2152) | `{pcb_tag}` | Bara={ipc.get('busbar_width_mm')} mm ({ipc.get('copper_oz')} oz×{ipc.get('layers')}), ΔT={ipc.get('delta_t_c')}°C, {kc_txt} | **{pcb_st}** |")
    elif any(s["step"] == "pcb" and s["status"] == "SKIPPED" for s in steps_log):
        lines.append("| Güç Dağıtım PCB (IPC-2152) | — | `--skip-pcb` ile atlandı | **SKIPPED** |")
    else:
        lines.append("| Güç Dağıtım PCB (IPC-2152) | — | Çalıştırılmadı veya hata verdi | **MISSING/FAIL** |")

    lines += ["", "## Temel Mimari & Seçilen Parçalar", ""]
    lines.append(f"- **Toplam Kütle (AUW):** `{mass_kg:.3f} kg` (`{mass_kg*1000:.0f} g`)")
    lines.append(f"- **Faydalı Yük:** `{spec['payload_g']:.0f} g` | **Hedef Süre:** `{target_endurance_min:.0f} dk` | **Rüzgar:** `{spec['wind_ms']} m/s` | **İrtifa:** `{spec['altitude_m']} m`")
    lines.append(f"- **Batarya:** `{spec['battery_name']}` (`{spec['cells']}S`, `{spec['battery_wh']:.1f} Wh`, yaklaşık `{spec['battery_mm']} mm`, konnektör `{spec['connector']}`)")
    lines.append(f"- **Uçuş Kontrolcü:** `{spec['fc_name']}` | **Ana Kablo:** `{spec['main_wire_awg']} AWG`")
    if mode in ("fixed_wing", "vtol"):
        lines.append(f"- **Kanat:** `S = {spec['wing_area_m2']:.4f} m²` | `b = {spec['span_m']:.3f} m` | `c = {spec['chord_m']*1000:.1f} mm` | Profil: `{spec['airfoil']} -> {spec['tip_airfoil']}` (`{spec['washout_deg']}°` washout)")
        lines.append(f"- **İtici Motor / Pervane:** `{spec['pusher_motor_name']}` | `{spec['pusher_prop_in']}\"` | Bağlantı: `{spec['pusher_mount_mm']} mm`")
        if mode == "vtol":
            lines.append(f"- **VTOL Kaldırma (4×):** `{spec['lift_motor_name']}` | `{spec['lift_prop_in']}\"` | Bağlantı: `{spec['lift_mount_mm']} mm` | Lift T/W: `{spec.get('vtol_lift_tw')}`")
    else:
        lines.append(f"- **Multirotor Düzeni:** `{spec['n_motors']} motor` | `{spec['prop_in']}\"` pervane | Motor bağlantı: `{spec['motor_mount_mm']} mm` | Kol boyu: `{spec.get('arm_len_m', 0)*1000:.0f} mm`")

    if bom_stdout:
        lines += ["", "## Tahmini BOM Maliyeti `[TAHMINI REFERANS FIYAT]`", "", "```text", bom_stdout, "```", ""]

    # Turkiye tedarikci baglantisi
    tr_sup = REFS_DIR / "tr_suppliers_verified.md"
    if tr_sup.exists():
        lines += [
            "## Türkiye Tedarikçi Referansları",
            "",
            f"- Doğrulanmış TR tedarikçi listesi ve güncel kaynak notları: [tr_suppliers_verified.md]({file_uri(tr_sup)})",
            "",
        ]
    else:
        lines += [
            "## Türkiye Tedarikçi Referansları",
            "",
            "- Satın alma öncesi canlı stok/fiyat kontrolü önerilen satıcılar: `thkmodelucak.com`, `robocombo.com`, `robotistan.com`, `motorobit.com`, `pilottr.com`, `direnc.net`, `kompozitshop.com`.",
            "",
        ]

    # Dosya baglantilari
    lines += ["## Üretilen Dosyalar (Tıklanabilir Bağlantılar)", "", "### Raporlar & Grafik Çıktıları", ""]
    for folder_label, folder in [("Raporlar", out_dir / "reports"), ("Grafikler", out_dir / "plots")]:
        if folder.exists():
            for fp in sorted(folder.iterdir()):
                if fp.is_file():
                    lines.append(f"- [{folder_label}/{fp.name}]({file_uri(fp)}) (`{fp.stat().st_size:,} B`)")

    cad_dir = out_dir / "cad"
    lines += ["", "### 3B CAD, Render & Baskı Rehberi", ""]
    if cad_dir.exists():
        for fp in sorted(cad_dir.iterdir()):
            if fp.is_file():
                lines.append(f"- [cad/{fp.name}]({file_uri(fp)}) (`{fp.stat().st_size:,} B`)")
    else:
        lines.append("- _CAD klasörü oluşturulmadı._")

    pcb_dir = out_dir / "pcb"
    lines += ["", "### PCB (KiCad, BOM, CPL & Görseller)", ""]
    if pcb_dir.exists():
        for fp in sorted(pcb_dir.iterdir()):
            if fp.is_file():
                lines.append(f"- [pcb/{fp.name}]({file_uri(fp)}) (`{fp.stat().st_size:,} B`)")
    else:
        lines.append("- _PCB klasörü oluşturulmadı._")

    # Uyarilar
    all_warnings: list[str] = []
    if c_rate_over:
        all_warnings.append(
            f"[battery_c_rate] Toplam tepe akim ({peak_a:.1f} A), pil surekli C-rate sinirini ({float(bat_max_a):.1f} A) asiyor ({spec.get('battery_name')}); gaz limiti, yuksek C-rate LiPo veya ek paralel grup onerilir."
        )
    if pcb:
        kc = pcb.get("kicad_cli", {})
        if (kc.get("erc_errors") or 0) > 0 or (kc.get("drc_errors") or 0) > 0:
            all_warnings.append(
                f"[pcb_kicad_cli] Gercek kicad-cli hatasi var: ERC={kc.get('erc_errors', 0)} error, DRC={kc.get('drc_errors', 0)} error, unconnected={kc.get('drc_unconnected', 0)}."
            )
        bd = pcb.get("board", {})
        bw, bh = bd.get("width_mm"), bd.get("height_mm")
        fw = cad.get("dimensions_mm", {}).get("fuse_w_mm") if cad else None
        if bw and bh and fw:
            inner_fw = float(fw) - 6.4
            if min(float(bw), float(bh)) > inner_fw:
                all_warnings.append(
                    f"[pcb_fit] Otomatik genisleyen PDB ({float(bw):.0f}×{float(bh):.0f} mm) govde ic genisliginden (~{inner_fw:.1f} mm, dis {float(fw):.1f} mm) buyuk; govde genisligi artirilmali veya PDB/ESC ayrilmalidir."
                )
            elif max(float(bw), float(bh)) > inner_fw:
                all_warnings.append(
                    f"[pcb_fit] PDB ({float(bw):.0f}×{float(bh):.0f} mm) govde genisligine ({float(fw):.1f} mm) gore yalnizca boylamasina yerlestirilebilir."
                )
    if perf:
        est_end = perf.get("endurance_calm_min") if mode in ("fixed_wing", "vtol") else perf.get("endurance_hover_calm_min")
        if est_end is not None and est_end < target_endurance_min * 0.90:
            all_warnings.append(
                f"[endurance] Tahmini sure ({est_end} dk) hedefin ({target_endurance_min:.0f} dk) altinda; daha yuksek Wh batarya paketi (or. ek paralel hucre) veya yapisal hafifletme onerilir."
            )
    for k, obj in results.items():
        if isinstance(obj, dict):
            for w in obj.get("warnings", []):
                all_warnings.append(f"[{k}] {w}")
    if all_warnings:
        lines += ["", "## Mühendislik Uyarıları", ""]
        for w in all_warnings:
            lines.append(f"- {w}")

    lines += [
        "",
        "## Adım Çalıştırma Özeti",
        "",
        "| Adım | Durum | Süre (s) |",
        "|---|---|---:|",
    ]
    for s in steps_log:
        lines.append(f"| `{s['step']}` | `{s['status']}` | {s['elapsed_s']:.2f} |")
    lines += [
        "",
        "> **Doğruluk Notu:** `[ANALITIK ON HESAP]` etiketli satırlar analitik mühendislik formülleriyle hesaplanmıştır. `[GERCEK COZUCU]` etiketi yalnızca `aerosandbox` VLM, `gmsh` 3B ağ veya `kicad-cli` ERC/DRC gerçekten çalıştığında kullanılır.",
        "",
    ]

    doc_path.write_text("\n".join(lines), encoding="utf-8")
    return doc_path


def main() -> None:
    ap = argparse.ArgumentParser(description="Tek komut uctan uca IHA uretim fabrikasi")
    ap.add_argument("--brief", type=str, default="", help="Dogal dil gorev tanimi (TR/EN)")
    ap.add_argument("--platform", choices=["fixed_wing", "multirotor", "vtol"], default=None)
    ap.add_argument("--n-motors", type=int, default=None)
    ap.add_argument("--payload-g", type=float, default=None)
    ap.add_argument("--endurance-min", type=float, default=None)
    ap.add_argument("--wind-ms", type=float, default=None)
    ap.add_argument("--altitude-m", type=float, default=None)
    ap.add_argument("--tier", choices=["economy", "balanced", "pro"], default=None)
    ap.add_argument("--cells", type=int, default=None)
    ap.add_argument("--airfoil", type=str, default="naca2412")
    ap.add_argument("--tip-airfoil", type=str, default="naca2410")
    ap.add_argument("--name", type=str, default=None)
    ap.add_argument("--out-dir", type=Path, default=None)
    ap.add_argument("--usd-try", type=float, default=None)
    ap.add_argument("--skip-cad", action="store_true")
    ap.add_argument("--skip-pcb", action="store_true")
    args = ap.parse_args()

    parsed = parse_brief(args.brief) if args.brief else {}
    platform = args.platform or parsed.get("platform") or "fixed_wing"
    default_nm = 4 if platform == "multirotor" else (5 if platform == "vtol" else 1)
    n_motors = args.n_motors or parsed.get("n_motors") or default_nm
    payload_g = args.payload_g if args.payload_g is not None else float(parsed.get("payload_g", 500.0))
    default_end = 30.0 if platform == "multirotor" else (90.0 if platform == "vtol" else 60.0)
    endurance_min = args.endurance_min if args.endurance_min is not None else float(parsed.get("endurance_min", default_end))
    wind_ms = args.wind_ms if args.wind_ms is not None else float(parsed.get("wind_ms", 8.0))
    altitude_m = args.altitude_m if args.altitude_m is not None else float(parsed.get("altitude_m", 100.0))
    tier = args.tier or parsed.get("tier") or ("pro" if endurance_min >= 90 else "balanced")

    auto_name = f"{platform.upper()}_{int(payload_g)}g_{int(endurance_min)}dk"
    name = slugify(args.name or auto_name)
    out_dir = (args.out_dir or (DEFAULT_OUT_ROOT / name)).resolve()

    reports_dir = out_dir / "reports"
    plots_dir = out_dir / "plots"
    cad_dir = out_dir / "cad"
    pcb_dir = out_dir / "pcb"
    for d in (reports_dir, plots_dir, cad_dir, pcb_dir):
        d.mkdir(parents=True, exist_ok=True)

    print(f"=== UAV FACTORY: {name} ({platform}) ===")
    print(f"  Payload={payload_g:.0f} g | Hedef={endurance_min:.0f} dk | Ruzgar={wind_ms} m/s | Irtifa={altitude_m} m | Tier={tier}")
    print(f"  Cikti: {out_dir}")

    steps_log: list[dict[str, Any]] = []
    results: dict[str, Any] = {}

    # 1. Parca secimi + sizing_config.json
    sizing_cfg, meta = select_propulsion_and_config(
        platform=platform,
        n_motors=n_motors,
        payload_g=payload_g,
        endurance_min=endurance_min,
        tier=tier,
        cells_filter=args.cells,
        name=name,
        reports_dir=reports_dir,
        steps_log=steps_log,
    )

    # 2. BOM maliyet
    bom_args = ["--sizing-json", str(reports_dir / "sizing_config.json"), "--frame-usd", "65" if platform == "vtol" else ("45" if platform == "fixed_wing" else "50")]
    if args.usd_try:
        bom_args += ["--usd-try", str(args.usd_try)]
    bom_rec = run_step("bom_cost", SCRIPTS_DIR / "uav_bom_cost.py", bom_args, steps_log)

    # 3. Kutle / CG / Itki / Pil raporu
    sizing_report_path = reports_dir / "sizing_report.json"
    run_step(
        "sizing_and_parts",
        SCRIPTS_DIR / "uav_sizing_and_parts.py",
        ["--input", str(reports_dir / "sizing_config.json"), "--output", str(sizing_report_path)],
        steps_log,
    )
    sizing_res = load_json_safe(sizing_report_path) or {}
    results["sizing"] = sizing_res

    mass_kg = float(sizing_res.get("total_mass_kg") or (meta.get("vtol_auw_g", meta["primary"]["auw_g"]) / 1000.0))
    bat = meta["battery"]
    cells = int(bat["cells"])
    v_nom = cells * 3.7
    battery_wh = float(sizing_res.get("battery", {}).get("energy_wh") or (v_nom * bat["capacity_mah"] / 1000.0))
    usable_frac = float(bat.get("usable_frac", 0.80))
    bat_max_a = round((float(bat["capacity_mah"]) / 1000.0) * float(bat.get("c_rating", 10)), 1)
    battery_mm = estimate_battery_dims(bat)
    max_elec_w = max(120.0, float(meta["peak_total_a"]) * v_nom * 0.90)

    # 4. Matching plot + aerodinamik / VLM / performans / yapisal / cok disiplinli
    if platform in ("fixed_wing", "vtol"):
        v_stall_target = 10.0 if mass_kg < 3.5 else 11.5
        v_cruise = 18.0 if mass_kg < 3.5 else 20.0
        v_dash = max(24.0, wind_ms * 1.9, v_cruise * 1.35)
        ar = 9.0 if endurance_min >= 90 else 8.2
        cd0 = 0.036 if platform == "vtol" else 0.030

        mp_json = reports_dir / "matching_plot.json"
        mp_png = plots_dir / "matching_plot.png"
        run_step(
            "matching_plot",
            SCRIPTS_DIR / "uav_matching_plot.py",
            [
                "--mode", platform,
                "--mass", f"{mass_kg:.4f}",
                "--altitude", f"{altitude_m}",
                "--aspect-ratio", f"{ar}",
                "--cl-max", "1.35",
                "--cd0", f"{cd0}",
                "--v-stall", f"{v_stall_target}",
                "--v-cruise", f"{v_cruise}",
                "--v-dash", f"{v_dash:.1f}",
                "--roc", "3.0",
                "--plot", str(mp_png),
                "--json", str(mp_json),
            ],
            steps_log,
        )
        mp_res = load_json_safe(mp_json) or {}
        results["matching"] = mp_res

        span_m = float(mp_res.get("wingspan_m") or 1.85)
        chord_m = float(mp_res.get("chord_m") or 0.22)
        wing_area_m2 = float(mp_res.get("wing_area_m2") or (span_m * chord_m))
        v_stall_actual = float(mp_res.get("v_stall_design_ms") or v_stall_target)
        h_tail_arm = round(max(0.55, 0.38 * span_m), 3)
        h_tail_area = round(0.50 * wing_area_m2 * chord_m / h_tail_arm, 4)
        v_tail_area = round(0.042 * wing_area_m2 * span_m / h_tail_arm, 4)

        wa_json = reports_dir / "wind_aero.json"
        run_step(
            "wind_aero",
            SCRIPTS_DIR / "uav_wind_aero.py",
            [
                "--mode", "fixed_wing",
                "--mass", f"{mass_kg:.4f}",
                "--altitude", f"{altitude_m}",
                "--wind", f"{wind_ms}",
                "--span", f"{span_m:.3f}",
                "--chord", f"{chord_m:.4f}",
                "--cl-max", "1.35",
                "--cd0", f"{cd0}",
                "--cruise", f"{v_cruise}",
                "--plot", str(plots_dir / "wind_aero.png"),
                "--json", str(wa_json),
            ],
            steps_log,
        )
        results["wind_aero"] = load_json_safe(wa_json)

        fp_json = reports_dir / "flight_performance.json"
        run_step(
            "flight_performance",
            SCRIPTS_DIR / "uav_flight_performance.py",
            [
                "--mode", "fixed_wing",
                "--mass", f"{mass_kg:.4f}",
                "--battery-wh", f"{battery_wh:.2f}",
                "--usable-frac", f"{usable_frac}",
                "--reserve-pct", "15" if bat.get("chem") == "Li-Ion" else "20",
                "--max-elec-w", f"{max_elec_w:.1f}",
                "--avionics-w", "9.0" if platform == "vtol" else "8.0",
                "--altitude", f"{altitude_m}",
                "--wind", f"{wind_ms}",
                "--cruise", f"{v_cruise}",
                "--span", f"{span_m:.3f}",
                "--chord", f"{chord_m:.4f}",
                "--cl-max", "1.35",
                "--cd0", f"{cd0}",
                "--plot", str(plots_dir / "flight_performance.png"),
                "--json", str(fp_json),
            ],
            steps_log,
        )
        results["flight_perf"] = load_json_safe(fp_json)

        vlm_json = reports_dir / "vlm_check.json"
        run_step(
            "vlm_check",
            SCRIPTS_DIR / "uav_vlm_check.py",
            [
                "--mass", f"{mass_kg:.4f}",
                "--span", f"{span_m:.3f}",
                "--chord", f"{chord_m:.4f}",
                "--taper", "0.72",
                "--washout-deg", "2.5",
                "--airfoil", args.airfoil,
                "--cruise", f"{v_cruise}",
                "--altitude", f"{altitude_m}",
                "--cd0", f"{cd0}",
                "--h-tail-area", f"{h_tail_area:.4f}",
                "--h-tail-arm", f"{h_tail_arm:.3f}",
                "--v-tail-area", f"{v_tail_area:.4f}",
                "--cg-x-mac", "0.28",
                "--plot", str(plots_dir / "vlm_polar.png"),
                "--json", str(vlm_json),
            ],
            steps_log,
        )
        results["vlm"] = load_json_safe(vlm_json)

        rf_json = reports_dir / "rf_link.json"
        run_step(
            "rf_and_autopilot",
            SCRIPTS_DIR / "uav_rf_and_autopilot.py",
            [
                "--link", "elrs_2400",
                "--tx-mw", "250",
                "--target-km", "5.0",
                "--platform", "fixed_wing",
                "--cells", str(cells),
                "--cruise-ms", f"{v_cruise}",
                "--stall-ms", f"{v_stall_actual:.2f}",
                "--json", str(rf_json),
                "--write-param", str(reports_dir / f"{name}_ardupilot.param"),
            ],
            steps_log,
        )
        results["rf_link"] = load_json_safe(rf_json)

        spar_od = 16.0 if mass_kg >= 3.2 else (14.0 if mass_kg >= 2.0 else 12.0)
        spar_id = spar_od - 2.0
        est_rpm = estimate_rpm_from_motor(meta["pusher"]["motor"]["name"], v_nom, 0.50)
        fea_json = reports_dir / "static_fea.json"
        run_step(
            "static_fea",
            SCRIPTS_DIR / "uav_static_fea.py",
            [
                "--case", "wing_spar",
                "--mass", f"{mass_kg:.4f}",
                "--load-factor", "3.5",
                "--length", f"{span_m/2.0:.3f}",
                "--profile", "tube",
                "--od-mm", f"{spar_od}",
                "--id-mm", f"{spar_id}",
                "--plot", str(plots_dir / "static_fea.png"),
                "--json", str(fea_json),
            ],
            steps_log,
        )
        results["static_fea"] = load_json_safe(fea_json)

        multi_json = reports_dir / "multi_analysis.json"
        run_step(
            "multi_analysis",
            SCRIPTS_DIR / "uav_multi_analysis.py",
            [
                "--mode", "fixed_wing",
                "--mac-mm", f"{chord_m*1000:.1f}",
                "--cg-x-mm", f"{chord_m*280:.1f}",
                "--wing-area-m2", f"{wing_area_m2:.4f}",
                "--span-m", f"{span_m:.3f}",
                "--h-tail-area-m2", f"{h_tail_area:.4f}",
                "--h-tail-arm-m", f"{h_tail_arm:.3f}",
                "--v-tail-area-m2", f"{v_tail_area:.4f}",
                "--v-tail-arm-m", f"{h_tail_arm:.3f}",
                "--arm-len-m", f"{span_m/2.0:.3f}",
                "--od-mm", f"{spar_od}",
                "--id-mm", f"{spar_id}",
                "--tip-mass-kg", "0.10",
                "--rpm", str(est_rpm),
                "--current-a", f"{meta['cont_current_a']}",
                "--voltage-v", f"{v_nom:.1f}",
                "--wire-awg", str(meta["main_wire_awg"]),
                "--wire-len-m", "0.45",
                "--plot", str(plots_dir / "multi_analysis.png"),
                "--json", str(multi_json),
            ],
            steps_log,
        )
        results["multi_analysis"] = load_json_safe(multi_json)

        spec = {
            "name": name,
            "platform": platform,
            "mass_kg": round(mass_kg, 4),
            "payload_g": payload_g,
            "endurance_target_min": endurance_min,
            "wind_ms": wind_ms,
            "altitude_m": altitude_m,
            "cells": cells,
            "battery_name": bat["name"],
            "battery_wh": round(battery_wh, 2),
            "battery_max_a": bat_max_a,
            "battery_mm": battery_mm,
            "fc_name": meta["fc"]["name"],
            "connector": meta["connector"],
            "main_wire_awg": meta["main_wire_awg"],
            "peak_current_a": round(float(meta["peak_total_a"]), 1),
            "cont_current_a": round(float(meta["cont_current_a"]), 1),
            "n_motors": meta["n_motors"],
            "n_servos": meta["n_servos"],
            "span_m": span_m,
            "chord_m": chord_m,
            "wing_area_m2": wing_area_m2,
            "airfoil": args.airfoil,
            "tip_airfoil": args.tip_airfoil,
            "washout_deg": 2.5,
            "pusher_motor_name": meta["pusher"]["motor"]["name"],
            "pusher_prop_in": meta["prop_in"],
            "pusher_mount_mm": meta["motor_mount_mm"],
            "lift_motor_name": meta["lift"]["motor"]["name"] if meta.get("lift") else None,
            "lift_prop_in": meta.get("lift_prop_in"),
            "lift_mount_mm": meta.get("lift_mount_mm"),
            "vtol_lift_tw": meta.get("vtol_lift_tw"),
            "board_mm": "65x45",
            "standoff_mm": "57x37",
        }
    else:
        # Multirotor
        prop_in = float(meta["prop_in"])
        prop_m = prop_in * 0.0254
        disc_area_total = n_motors * math.pi * ((prop_m / 2.0) ** 2)
        frontal_area = round(0.05 + 0.03 * ((prop_in / 7.0) ** 2), 3)
        # Motor eksen yaricapi: pervane uc-uc acikligi >= 30 mm
        r_motor_m = (prop_m + 0.032) / (2.0 * math.sin(math.pi / max(3, n_motors)))
        arm_len_m = round(max(0.14, r_motor_m - 0.05), 3)
        v_cruise = 10.0

        wa_json = reports_dir / "wind_aero.json"
        run_step(
            "wind_aero",
            SCRIPTS_DIR / "uav_wind_aero.py",
            [
                "--mode", "multirotor",
                "--mass", f"{mass_kg:.4f}",
                "--altitude", f"{altitude_m}",
                "--wind", f"{wind_ms}",
                "--frontal-area", f"{frontal_area}",
                "--plot", str(plots_dir / "wind_aero.png"),
                "--json", str(wa_json),
            ],
            steps_log,
        )
        results["wind_aero"] = load_json_safe(wa_json)

        fp_json = reports_dir / "flight_performance.json"
        run_step(
            "flight_performance",
            SCRIPTS_DIR / "uav_flight_performance.py",
            [
                "--mode", "multirotor",
                "--mass", f"{mass_kg:.4f}",
                "--battery-wh", f"{battery_wh:.2f}",
                "--usable-frac", f"{usable_frac}",
                "--reserve-pct", "15" if bat.get("chem") == "Li-Ion" else "20",
                "--max-elec-w", f"{max_elec_w:.1f}",
                "--avionics-w", "8.0",
                "--altitude", f"{altitude_m}",
                "--wind", f"{wind_ms}",
                "--cruise", f"{v_cruise}",
                "--n-motors", str(n_motors),
                "--disc-area-total", f"{disc_area_total:.4f}",
                "--frontal-area", f"{frontal_area}",
                "--plot", str(plots_dir / "flight_performance.png"),
                "--json", str(fp_json),
            ],
            steps_log,
        )
        results["flight_perf"] = load_json_safe(fp_json)

        rf_json = reports_dir / "rf_link.json"
        run_step(
            "rf_and_autopilot",
            SCRIPTS_DIR / "uav_rf_and_autopilot.py",
            [
                "--link", "elrs_2400",
                "--tx-mw", "250",
                "--target-km", "3.0",
                "--platform", "multirotor",
                "--cells", str(cells),
                "--cruise-ms", f"{v_cruise}",
                "--stall-ms", "0",
                "--json", str(rf_json),
                "--write-param", str(reports_dir / f"{name}_ardupilot.param"),
            ],
            steps_log,
        )
        results["rf_link"] = load_json_safe(rf_json)

        fea_json = reports_dir / "static_fea.json"
        run_step(
            "static_fea",
            SCRIPTS_DIR / "uav_static_fea.py",
            [
                "--case", "arm",
                "--mass", f"{mass_kg:.4f}",
                "--load-factor", "2.0",
                "--length", f"{arm_len_m:.3f}",
                "--profile", "rect_hollow",
                "--width-mm", "16",
                "--height-mm", "10",
                "--wall-mm", "2.5",
                "--E-gpa", "65.0",
                "--yield-mpa", "450.0",
                "--n-motors", str(n_motors),
                "--tw-peak", str(sizing_res.get("propulsion", {}).get("thrust_to_weight") or 2.2),
                "--plot", str(plots_dir / "static_fea.png"),
                "--json", str(fea_json),
            ],
            steps_log,
        )
        results["static_fea"] = load_json_safe(fea_json)

        multi_json = reports_dir / "multi_analysis.json"
        mr_rpm = estimate_rpm_from_motor(meta["primary"]["motor"]["name"], v_nom, 0.45)
        run_step(
            "multi_analysis",
            SCRIPTS_DIR / "uav_multi_analysis.py",
            [
                "--mode", "multirotor",
                "--arm-len-m", f"{arm_len_m:.3f}",
                "--od-mm", "18.0",
                "--id-mm", "15.0",
                "--E-gpa", "65.0",
                "--tip-mass-kg", f"{(meta['primary']['motor']['mass_g'] + meta['primary']['prop']['mass_g'])/1000.0:.3f}",
                "--rpm", str(mr_rpm),
                "--current-a", f"{meta['cont_current_a']}",
                "--voltage-v", f"{v_nom:.1f}",
                "--wire-awg", str(meta["main_wire_awg"]),
                "--wire-len-m", "0.28",
                "--plot", str(plots_dir / "multi_analysis.png"),
                "--json", str(multi_json),
            ],
            steps_log,
        )
        results["multi_analysis"] = load_json_safe(multi_json)

        spec = {
            "name": name,
            "platform": "multirotor",
            "mass_kg": round(mass_kg, 4),
            "payload_g": payload_g,
            "endurance_target_min": endurance_min,
            "wind_ms": wind_ms,
            "altitude_m": altitude_m,
            "cells": cells,
            "battery_name": bat["name"],
            "battery_wh": round(battery_wh, 2),
            "battery_max_a": bat_max_a,
            "battery_mm": battery_mm,
            "fc_name": meta["fc"]["name"],
            "connector": meta["connector"],
            "main_wire_awg": meta["main_wire_awg"],
            "peak_current_a": round(float(meta["peak_total_a"]), 1),
            "cont_current_a": round(float(meta["cont_current_a"]), 1),
            "n_motors": n_motors,
            "n_servos": 0,
            "prop_in": prop_in,
            "motor_name": meta["primary"]["motor"]["name"],
            "motor_mount_mm": meta["motor_mount_mm"],
            "arm_len_m": arm_len_m,
            "layout": "x",
            "board_mm": "42x42",
            "standoff_mm": "30.5x30.5",
        }

    # 5. SHGM kontrolu
    shgm_json = reports_dir / "shgm.json"
    run_step(
        "shgm_check",
        SCRIPTS_DIR / "uav_shgm_check.py",
        ["--mass-kg", f"{mass_kg:.4f}", "--json", str(shgm_json)],
        steps_log,
    )
    results["shgm"] = load_json_safe(shgm_json)

    # unified spec.json yaz
    spec_path = reports_dir / "spec.json"
    spec_path.write_text(json.dumps(spec, indent=2, ensure_ascii=False), encoding="utf-8")

    # 6. 3B CAD uretimi (contract posted to @cad_fw & @cad_mr)
    if not args.skip_cad:
        if platform in ("fixed_wing", "vtol"):
            cad_args = [
                "--mode", platform,
                "--out-dir", str(cad_dir),
                "--name", name,
                "--mass-kg", f"{mass_kg:.4f}",
                "--span-m", f"{spec['span_m']:.3f}",
                "--chord-m", f"{spec['chord_m']:.4f}",
                "--airfoil", spec["airfoil"],
                "--tip-airfoil", spec["tip_airfoil"],
                "--washout-deg", f"{spec['washout_deg']}",
                "--pusher-prop-in", f"{spec['pusher_prop_in']}",
                "--pusher-mount-mm", str(spec["pusher_mount_mm"]),
                "--battery-mm", spec["battery_mm"],
                "--payload-g", f"{payload_g}",
                "--spec-json", str(spec_path),
            ]
            if platform == "vtol":
                cad_args += [
                    "--lift-prop-in", f"{spec['lift_prop_in']}",
                    "--lift-mount-mm", str(spec["lift_mount_mm"]),
                ]
            run_step("cad_fixedwing_vtol", SCRIPTS_DIR / "uav_cad_fixedwing_vtol.py", cad_args, steps_log, timeout_s=420)
        else:
            cad_args = [
                "--mode", "multirotor",
                "--out-dir", str(cad_dir),
                "--name", name,
                "--mass-kg", f"{mass_kg:.4f}",
                "--n-motors", str(n_motors),
                "--prop-in", f"{spec['prop_in']}",
                "--layout", spec.get("layout", "x"),
                "--motor-mount-mm", str(spec["motor_mount_mm"]),
                "--battery-mm", spec["battery_mm"],
                "--payload-g", f"{payload_g}",
                "--spec-json", str(spec_path),
            ]
            run_step("cad_multirotor", SCRIPTS_DIR / "uav_cad_multirotor.py", cad_args, steps_log, timeout_s=420)
        results["cad"] = load_json_safe(cad_dir / "cad_report.json")
    else:
        steps_log.append({"step": "cad", "script": "", "status": "SKIPPED", "returncode": 0, "elapsed_s": 0.0, "stdout": "", "stderr": "--skip-cad", "cmd": ""})

    # 7. PCB uretimi (contract posted to @pcb_gen)
    if not args.skip_pcb:
        pcb_args = [
            "--platform", platform,
            "--out-dir", str(pcb_dir),
            "--name", f"{name}_PDB",
            "--cells", str(cells),
            "--peak-current-a", f"{spec['peak_current_a']:.1f}",
            "--cont-current-a", f"{spec['cont_current_a']:.1f}",
            "--n-motors", str(spec["n_motors"]),
            "--n-servos", str(spec["n_servos"]),
            "--connector", spec["connector"],
            "--board-mm", spec["board_mm"],
            "--standoff-mm", spec["standoff_mm"],
            "--copper-oz", "2.0",
            "--max-dt-c", "20.0",
            "--spec-json", str(spec_path),
        ]
        run_step("pcb_generator", SCRIPTS_DIR / "uav_pcb_generator.py", pcb_args, steps_log, timeout_s=240)
        results["pcb"] = load_json_safe(pcb_dir / "pcb_report.json")
    else:
        steps_log.append({"step": "pcb", "script": "", "status": "SKIPPED", "returncode": 0, "elapsed_s": 0.0, "stdout": "", "stderr": "--skip-pcb", "cmd": ""})

    # 8. Pipeline durum JSON + Master PROJE_DOSYASI.md
    (reports_dir / "pipeline_status.json").write_text(json.dumps(steps_log, indent=2, ensure_ascii=False), encoding="utf-8")
    doc_path = write_project_dossier(
        out_dir=out_dir,
        spec=spec,
        brief_text=args.brief,
        steps_log=steps_log,
        results=results,
        bom_stdout=bom_rec["stdout"],
        target_endurance_min=endurance_min,
    )

    n_ok = sum(1 for s in steps_log if s["status"] == "OK")
    n_bad = sum(1 for s in steps_log if s["status"] not in ("OK", "SKIPPED"))
    print(f"\n=== TAMAMLANDI: {n_ok} OK | {n_bad} HATA/EKSIK ===")
    print(f"  Proje Dosyasi: {doc_path}")


if __name__ == "__main__":
    main()
