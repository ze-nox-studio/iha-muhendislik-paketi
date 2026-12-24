# İHA Çok Disiplinli Analiz Matrisi ve GO/NO-GO Kapıları

| Analiz | Hedef / Kabul Eşiği | Riskli Durum | Aksiyon / Gerçek Çözücü |
|---|---|---|---|
| **Yatay Kuyruk Hacmi ($V_H$)** | `0.35 – 0.65` (tipik sabit kanat) | `< 0.30` | Kuyruk kolunu uzat veya yatay kuyruk alanını büyüt |
| **Dikey Kuyruk Hacmi ($V_V$)** | `0.025 – 0.055` | `< 0.020` | Dikey stabilizatör alanını büyüt |
| **CG (% MAC)** | `%25 – %33 MAC` | `> %35 MAC` | Pili öne kaydır (kuyruk ağır uçuş düşme sebebidir) |
| **Doğal Frekans / RPM Ayrımı** | `|f_1 - f_exc| / f_1 >= %20` | `< %15` | Kol/spar rijitliğini değiştir veya farklı pervane/RPM seç |
| **Güç Kablosu Gerilim Düşümü** | `< %3.0` (gidiş-dönüş toplam) | `> %5.0` | Daha kalın AWG kabloya geç veya kabloyu kısalt |
| **Güvenlik Katsayısı (FoS)** | Metal `>= 1.5`, Karbon/3B `>= 2.0` | `< 1.5` | `uav_static_fea.py` ve ardından `calculix_gmsh_run_fea` çalıştır |

## Gerçek Çözücü Köprüleri

- **3B Modal / Statik FEA:** `gmsh` + `calculix_ccx` (`calculix_gmsh_run_fea`) veya `ansys_mechanical_or_fluent_run`
- **3B CFD / Aerodinamik:** XFLR5 / AVL / OpenFOAM / Ansys Fluent
- **Güç Elektroniği / Geçici Rejim:** `ngspice_run_simulation` veya `ltspice_run_simulation`
- **PCB Akım ve Sıcak Nokta:** `pcb-current-check`
