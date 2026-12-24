# Airfoil Coordinate Library (`data/airfoils/`)

Standard **Selig / UIUC `.dat` format**: line 1 is header name, followed by `(x/c, y/c)` pairs ordered **`TE (1.0) → upper surface → LE (0.0) → lower surface → TE (1.0)`** with no duplicate leading-edge point.

| File | Name | Points | Source | Max Thick. | Max Camber | Typical UAV Use / Archive Ref |
|---|---|---:|---|---|---|---|
| `naca2412.dat` | NACA 2412 | 35 | UIUC (`m-selig.ae.illinois.edu/ads/coord/naca2412.dat`) | 12.0% @ 30% | 2.0% @ 40% | Classic high-wing root / general trainer |
| `naca2410.dat` | NACA 2410 | 35 | UIUC (`m-selig.ae.illinois.edu/ads/coord/naca2410.dat`) | 10.0% @ 30% | 2.0% @ 40% | Wing tip paired w/ `2412` (Avenger tip ref) |
| `naca4412.dat` | NACA 4412 | 35 | UIUC (`m-selig.ae.illinois.edu/ads/coord/naca4412.dat`) | 12.0% @ 30% | 4.0% @ 40% | High-lift / slow-cruise cargo fixed-wing |
| `naca3410.dat` | NACA 3410 | 101 | **Analytical NACA 4-digit** (`m=0.03, p=0.40, t=0.10`, cosine spacing, open TE `-0.1015`) — not hosted on UIUC | 10.0% @ 29% | 3.0% @ 41% | Lambda Griffin wing root ref |
| `naca2408.dat` | NACA 2408 | 35 | UIUC (`m-selig.ae.illinois.edu/ads/coord/naca2408.dat`) | 8.0% @ 30% | 2.0% @ 40% | Lambda Griffin wing tip ref |
| `naca0010.dat` | NACA 0010 | 35 | UIUC (`m-selig.ae.illinois.edu/ads/coord/naca0010.dat`) | 10.0% @ 30% | 0.0% (sym.) | Horizontal / vertical tail surfaces (H-tail/V-tail) |
| `clarky.dat` | Clark Y | 121 | UIUC Selig (`m-selig.ae.illinois.edu/ads/coord_seligFmt/clarky.dat`) | 11.7% @ 28% | 3.4% @ 42% | Flat-bottom easy-build / STOL utility wing |
| `e205.dat` | Eppler E205 | 61 | UIUC (`m-selig.ae.illinois.edu/ads/coord/e205.dat`) | 10.5% @ 30% | 3.0% @ 34% | Flightory Stallion / Stallion VTOL ref |
| `mh32.dat` | MH 32 | 68 | UIUC (`m-selig.ae.illinois.edu/ads/coord/mh32.dat`) | 8.7% @ 30% | 2.4% @ 44% | Fast low-drag cruise / efficiency sailplane-UAV |
| `sd7037.dat` | SD7037-092-88 | 61 | UIUC (`m-selig.ae.illinois.edu/ads/coord/sd7037.dat`) | 9.2% @ 29% | 3.0% @ 40% | High L/D low-Reynolds endurance UAV |
| `pw75.dat` | PW75 (reflex) | 161 | Airfoil Tools (`airfoiltools.com/airfoil/seligdatfile?airfoil=pw75-pw`), cross-checked vs. `aerodesign.de` (Peter Wick, *Aufwind* 4/2005) | 8.9% @ 27% | 1.5% @ 23% (`-0.08%` reflex @ 85%) | Tailless plank / Flightory Mini Plank ref |

> Note: The 5 UIUC NACA 4-digit files (`naca2412`, `2410`, `4412`, `2408`, `0010`) contain 35 authentic UIUC stations; CAD lofting scripts should resample with cubic splines before generating ribs or Lofts.
