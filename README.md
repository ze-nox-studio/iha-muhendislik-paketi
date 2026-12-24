# iha-muhendislik-paketi

Tek çatıda birleştirilmiş, tek komutluk (`scripts/uav_factory.py`) sabit kanat, multirotor ve VTOL İHA mühendislik ve üretim becerisi (Google Antigravity / Agent Skills uyumlu).

## Kapsam (37 kaynak dosya, 13.331 satır)

- `SKILL.md` (68 satır) — kompakt yönlendirme ve iç yerleşim kuralları
- `scripts/` (16 Python betiği, 11.980 satır) — `uav_factory.py` orkestratörü, `uav_part_selector.py`, `uav_bom_cost.py`, `uav_sizing_and_parts.py`, `uav_matching_plot.py`, `uav_wind_aero.py`, `uav_flight_performance.py`, `uav_vlm_check.py`, `uav_rf_and_autopilot.py`, `uav_static_fea.py`, `uav_multi_analysis.py`, `uav_shgm_check.py`, `uav_cad_template.py`, `uav_cad_fixedwing_vtol.py`, `uav_cad_multirotor.py`, `uav_pcb_generator.py`
- `data/` (14 dosya, 1.031 satır) — `uav_parts_catalog.json` v2.0, `tooling_status.json` ve 11 Selig `.dat` airfoil profili
- `references/` (6 dosya, 252 satır) — Türkiye tedarikçi notları, arşiv kıyaslamaları, malzeme limitleri, uçuş formülleri, analiz kapıları ve ilk uçuş kontrol listesi

## Hızlı Kullanım

```powershell
$env:PYTHONSAFEPATH='1'
& 'C:\Python314\python.exe' scripts\uav_factory.py --brief "2 saat uçan 500 g taşıyan sabit kanat" --out-dir .\out_fw
```
