---
name: iha-muhendislik-paketi
description: >-
  Tek çatıda tam İHA (sabit kanat, multirotor, VTOL) mühendislik ve üretim
  paketi: tek komut fabrika (`uav_factory.py`), COTS parça seçimi, BOM,
  Raymer/Sadraey matching plot, AeroSandbox VLM/Prandtl kontrolü, rüzgar/uçuş/
  statik FEA/titreşim/RF/SHGM analizleri, iç yerleşimli 3B CAD (STEP/STL/DXF/
  gmsh) ve 2 oz IPC-2152 PDB PCB (KiCad/BOM/CPL). Sadece İHA/drone tasarımı,
  analizi veya üretimi istendiğinde aktive et.
---

# İHA Mühendislik Paketi (Tek Beceri)

Bağlam tasarrufu için tüm İHA araçları bu tek beceridedir. **Yalnızca gereken betik veya referansı çalıştır/oku.**

- Python: `C:\Python314\python.exe` (`$env:PYTHONSAFEPATH='1'`)
- Doğruluk: Gerçek çözücü (`aerosandbox` VLM, `gmsh` 3B ağ, `kicad-cli` ERC/DRC) fiilen koşmadan **`[GERÇEK ÇÖZÜCÜ]`** yazma; analitik sonuçlar **`[ANALİTİK ÖN HESAP]`** olarak etiketlenir.
- Yerel arşiv: `C:\Users\ZENOX\.gemini\antigravity\archives\iha_ucak_stl_arsiv\uçak stl-20261224T171616Z-1-001.zip`

## Tek Komut Fabrika (`uav_factory.py`)

```powershell
$env:PYTHONSAFEPATH='1'
C:\Python314\python.exe "C:\Users\ZENOX\.gemini\config\skills\iha-muhendislik-paketi\scripts\uav_factory.py" `
  --brief "2 saat uçan 500 g taşıyan sabit kanat"
```

Örnek görev cümleleri: `"30 dk uçan 1 kg taşıyan quadcopter"` | `"90 dk uçan 600 g taşıyan VTOL"`. Çıktı: `reports/`, `plots/`, `cad/`, `pcb/`, `PROJE_DOSYASI.md`.

## Kesin 3B Gövde ve İç Yerleşim Kuralı

Boş kabuk teslim etme; her CAD çıktısında `4view.png` + iç kesit render ile doğrula:
1. Burun kamera/faydalı yük yuvası (`19×19 mm`) + soğutma giriş/çıkış menfezi.
2. Kızaklı pil tablası (`CG = %25–%33 MAC` ayarı, kayış yuvaları).
3. Aviyonik rafı: `FC`/`PDB` için M3 kuleler (`30.5×30.5` / `20×20 mm`), üst `GPS` yuvası, ayrık `ELRS`/`VTX` cepleri.
4. Servo cepleri, kablo tünelleri, ayrı kontrol yüzeyleri ve pervane açıklık kontrolleri.
5. Kanat içi her `45–55 mm`'de delikli kaburga (rib), çift karbon spar kanalı ve `2°–3°` washout; multirotorda `CNC .dxf` plakalar/kollar ve iniş takımı.
6. Malzeme: Kabuk `LW-PLA`, firewall/boom kelepçesi `PETG/PC/Alüminyum`; gerçek ince cidar kütlesi.

## Betikler (`scripts/`)

| Betik | Görev |
|---|---|
| `uav_factory.py` | **Tek komut orkestratör** (TR/EN `--brief` -> analiz + CAD + PCB + `PROJE_DOSYASI.md`) |
| `uav_part_selector.py` | COTS motor/pervane/ESC/pil/FC/AWG/XT60-XT90 seçici (`data/uav_parts_catalog.json`) |
| `uav_bom_cost.py` | Tahmini USD/TRY BOM maliyeti + yedek/kargo payı |
| `uav_sizing_and_parts.py` | Kütle bütçesi, 3B CG, `% MAC`, `T/W`, ESC/pil uyumu |
| `uav_matching_plot.py` | Raymer/Sadraey `W/S`–`T/W` eşleşme grafiği ve kanat/itki boyutlandırma |
| `uav_wind_aero.py` | Atmosfer `rho(h)`, Reynolds, stall, `L/D`, rüzgar/eğim açısı |
| `uav_flight_performance.py` | Hız zarfı, `Wh/km`, tırmanış, rüzgarlı menzil/süre + 4'lü grafik |
| `uav_vlm_check.py` | AeroSandbox VLM (yoksa Prandtl lifting-line analitik yedek) polar ve statik marj |
| `uav_rf_and_autopilot.py` | RF link bütçesi (FSPL, %60 Fresnel) + başlangıç ArduPilot `.param` |
| `uav_static_fea.py` | Kanat spar / multirotor kol `V(y)`, `M(y)`, `σ`, sehim, `FoS` |
| `uav_multi_analysis.py` | `VH`/`VV` stabilite, `f1` vs `1P/BPF` rezonans, `I²R`/gerilim düşümü |
| `uav_shgm_check.py` | Türkiye SHGM sınıfı (`İHA0–İHA3`) ve kütle marjı |
| `uav_cad_fixedwing_vtol.py` | Sabit kanat / VTOL tam iç yerleşimli `.step`/`.stl`/`.msh` + kesit render |
| `uav_cad_multirotor.py` | Multirotor tam iç yerleşimli `.step`/`.stl`/`.dxf`/`.msh` + kesit render |
| `uav_pcb_generator.py` | Parametrik `2 oz` IPC-2152 PDB (`.kicad_pro`/`.sch`/`.pcb`, BOM/CPL, PNG) |
| `uav_cad_template.py` | Hızlı NACA 4-basamaklı kanat `.step`/`.stl` ve `.dxf` kaburga şablonu |

## Referanslar (`references/` — sadece lazım olanı oku)

- `archive_benchmarks.md` — Yerel arşiv model verileri.
- `tr_suppliers_verified.md` — Doğrulanmış TR tedarikçi notları.
- `materials_and_limits.md` — Malzeme mekanik değerleri ve `FoS` limitleri.
- `flight_formulas_and_limits.md` — Uçuş mekaniği formülleri ve rezerv sınırları.
- `analysis_matrix_and_gates.md` — GO/NO-GO eşikleri ve çözücü köprüleri.
- `wiring_and_preflight_checklist.md` — Kablo/konnektör ve ilk uçuş sırası.
