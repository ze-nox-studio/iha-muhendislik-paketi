#!/usr/bin/env python3
"""
Parametrik NACA 4-basamakli kanat profili uretici:
- build123d ile spar delikli 3B kanat segmenti (.step ve .stl)
- ezdxf ile lazer kesim 2B kaburga sablonu (.dxf)
"""
from __future__ import annotations

import argparse
import math
from pathlib import Path


def naca4_coords(code: str, n_points: int = 80, chord: float = 200.0) -> list[tuple[float, float]]:
    if len(code) != 4 or not code.isdigit():
        raise ValueError("NACA kodu 4 basamakli olmalidir (or. 2412, 4412, 0012).")
    m = int(code[0]) / 100.0
    p = int(code[1]) / 10.0
    t = int(code[2:]) / 100.0

    # Kosinus dagilimi: hucum kenarinda daha sik noktalar
    beta = [math.pi * i / (n_points - 1) for i in range(n_points)]
    xs = [0.5 * (1.0 - math.cos(b)) for b in beta]

    upper: list[tuple[float, float]] = []
    lower: list[tuple[float, float]] = []
    for x in xs:
        yt = 5.0 * t * (
            0.2969 * math.sqrt(x)
            - 0.1260 * x
            - 0.3516 * (x ** 2)
            + 0.2843 * (x ** 3)
            - 0.1036 * (x ** 4)  # kapali firar kenari
        )
        if m == 0 or p == 0:
            yc, dyc = 0.0, 0.0
        elif x < p:
            yc = (m / (p ** 2)) * (2 * p * x - x ** 2)
            dyc = (2 * m / (p ** 2)) * (p - x)
        else:
            yc = (m / ((1 - p) ** 2)) * ((1 - 2 * p) + 2 * p * x - x ** 2)
            dyc = (2 * m / ((1 - p) ** 2)) * (p - x)
        theta = math.atan(dyc)
        upper.append(((x - yt * math.sin(theta)) * chord, (yc + yt * math.cos(theta)) * chord))
        lower.append(((x + yt * math.sin(theta)) * chord, (yc - yt * math.cos(theta)) * chord))

    # Kapali poligon: firar -> ust -> hucum -> alt -> firar
    return list(reversed(upper)) + lower[1:-1]


def export_dxf_rib(pts: list[tuple[float, float]], spar_x: float, spar_r: float, out_dxf: Path) -> None:
    import ezdxf

    doc = ezdxf.new("R2010")
    msp = doc.modelspace()
    msp.add_lwpolyline(pts, close=True, dxfattribs={"layer": "OUTER"})
    if spar_r > 0:
        msp.add_circle((spar_x, 0.0), spar_r, dxfattribs={"layer": "SPAR_HOLE"})
    doc.saveas(str(out_dxf))


def export_step_stl_wing(
    pts: list[tuple[float, float]],
    span_mm: float,
    spar_x: float,
    spar_r: float,
    out_step: Path,
    out_stl: Path,
) -> None:
    import build123d as b3d

    with b3d.BuildPart() as part:
        with b3d.BuildSketch():
            b3d.Polygon(*pts, align=None)
            if spar_r > 0:
                with b3d.Locations((spar_x, 0.0)):
                    b3d.Circle(spar_r, mode=b3d.Mode.SUBTRACT)
        b3d.extrude(amount=span_mm)

    b3d.export_step(part.part, str(out_step))
    b3d.export_stl(part.part, str(out_stl))


def main() -> None:
    ap = argparse.ArgumentParser(description="Parametrik NACA 4-basamakli IHA kanat CAD uretici")
    ap.add_argument("--naca", default="2412", help="4 basamakli NACA kodu (or. 2412)")
    ap.add_argument("--chord-mm", type=float, default=220.0)
    ap.add_argument("--span-mm", type=float, default=300.0)
    ap.add_argument("--spar-d-mm", type=float, default=14.0)
    ap.add_argument("--spar-x-frac", type=float, default=0.30, help="Spar X konumu (veter orani)")
    ap.add_argument("--dxf-only", action="store_true")
    ap.add_argument("--out-dir", type=Path, default=Path("./uav_cad_out"))
    args = ap.parse_args()

    args.out_dir.mkdir(parents=True, exist_ok=True)
    pts = naca4_coords(args.naca, chord=args.chord_mm)
    spar_x = args.chord_mm * args.spar_x_frac
    spar_r = args.spar_d_mm / 2.0

    dxf_path = args.out_dir / f"rib_NACA{args.naca}_{int(args.chord_mm)}mm.dxf"
    export_dxf_rib(pts, spar_x, spar_r, dxf_path)
    print(f"DXF kaburga uretildi : {dxf_path}")

    if not args.dxf_only:
        step_path = args.out_dir / f"wing_NACA{args.naca}_{int(args.span_mm)}mm.step"
        stl_path = args.out_dir / f"wing_NACA{args.naca}_{int(args.span_mm)}mm.stl"
        export_step_stl_wing(pts, args.span_mm, spar_x, spar_r, step_path, stl_path)
        print(f"STEP kanat uretildi  : {step_path}")
        print(f"STL kanat uretildi   : {stl_path}")


if __name__ == "__main__":
    main()
