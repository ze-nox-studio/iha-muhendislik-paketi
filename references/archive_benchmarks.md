# Kullanıcının Yerel İHA Arşivinden Çıkarılan Gerçek Referans Verileri

Kaynak arşiv: `C:\Users\ZENOX\.gemini\antigravity\archives\iha_ucak_stl_arsiv\uçak stl-20261224T171616Z-1-001.zip` (1.42 GB, 32 farklı 3B basılabilir uçak/İHA/VTOL paketi + 32 görsel).

Yeni bir sabit kanat veya VTOL İHA tasarlarken aşağıdaki uçuşla kanıtlanmış parametreleri kıyaslama noktası (benchmark) olarak kullan. STEP dosyası içeren tasarımlar doğrudan `build123d` / CAD ile özelleştirilebilir.

## 1. Karşılaştırmalı Aerodinamik ve Yapısal Tablo

| Model | Sınıf | Açıklık (m) | Alan (dm²) | AR | Kök / Uç Profil | AUW / MTOW | Seyir Hızı | CG | Ana Spar (mm) | Verim / Not |
|---|---|---:|---:|---:|---|---|---|---|---|---|
| **Titan Dynamics Avenger** | Uzun menzil sabit kanat | 2.224 | 37.83 | 12.8 | `NACA 6414` / `NACA 2410` (2°→0° burulma) | maks. 4.5 kg | 40–55 km/s | - | 4× `8×1000` CF | `L/D max = 15`, `1.5 Wh/km`, `4S6P 21Ah` ile >250 km / 4 sa |
| **Flightory Stallion** | Çift motorlu modüler İHA | 1.340 | 26.5 | 5.6 | `Eppler E205` | 1.5–3.0 kg | 60–70 km/s | 60 mm (kök LE) | `10×800` + `8×600` + `16×435` kuyruk | %40 gazda ~4 A, `4S6P 21Ah` ile >4 sa |
| **Flightory Stallion VTOL** | 2+1 tilt-rotor VTOL | 1.340 | 26.5 | 5.6 | `Eppler E205` | VTOL dönüştürülmüş | 60–70 km/s | 60 mm | Stallion + tilt motor mount | Klasik trimotor (ön 2 tilt + arka 1 sabit), **STEP mevcut** |
| **Lambda Griffin** | Modüler İHA / VTOL (`GX1`/`GX2`/`GX4`) | 1.250 | 24.4 | 6.03 | `NACA 3410` / `NACA 2408` (kuyruk `1410/0010`) | 2.5 kg (el) / 3.5 kg (VTOL) | 50–70 km/s | - | `8×6×1000` + `6×4×1000` + 2× `10×10×8.5×500` kare boom | `1.1 Wh/km` @ 1.65 kg (`GX1-A`) |
| **Flightory Mini Plank** | Mini uçan kanat / plank | 0.650 | 12.5 | 3.43 | `PW75` (reflex) | 0.30–0.40 kg | 45–55 km/s | 35 mm (LE) | - | 2°–4° AoA en verimli, **STEP mevcut** |
| **Craycle Discover V2** | FPV sabit kanat | - | - | - | - | 647.1 g (sadece baskı) | - | - | `6×500` CF çubuk | Tam `Slicer Settings` + `Part List` + INAV config |
| **F-14 Twin 50mm EDF v1.5** | Çift EDF, değişken oklu jet | 0.967 (açık) / 0.563 (katlı) | - | - | - | 1.35 kg (PLA+4S 3300) / ~980 g (LW-PLA+3S 2200), maks. 1.4 kg | - | Kanat pivot noktası veya hafif gerisi | 6 mm CF boru (`2×340`, `2×22`, `2×40`) + `6×1 mm` şerit (`2×262`, `2×350`) | Boy `963 mm`, 2× 50mm EDF (4S KV4500 / 3S KV5400), 2× 40A ESC, 6× 9g servo, TWR `1.2` |
| **Falcon Mini** | Mini itici (pusher) RC | 0.560 | - | - | - | - | - | - | - | Thingiverse `#3322535` (`turbi`, CC-BY 3.0), CR-10 PLA G-code'ları |

## 2. Arşivdeki STEP Dosyalı Modeller (Doğrudan CAD Düzenlemeye Uygun)

- `STALLION-VTOL-FILES.zip` — ön/arka motor yatakları, boom ve kanat **STEP** + manuel + kablolama şeması
- `TALON-1400-V2-FILES.zip` — 85 adet **STEP/CAD** (`4108 MOTOR MOUNT.STEP`, `FIREWALL.STEP`, `BATTERY PAD.STEP` dahil) + kablolama şeması
- `MINI_PLANK.zip` — gövde, kapak ve kanat kökü **STEP** + manuel
- `F-14 Twin 50mm EDF v1.5.rar` — `F-14.blend` Blender kaynak dosyası + Cura profilleri (`.curaprofile`)

## 3. Arşivden Öğrenilen 3B Baskı ve Malzeme Kuralları

- **Ana kabuk (LW-PLA — Griffin / Stallion / Eclipson doğrulaması):**
  - Griffin / OrcaSlicer: `0.4 mm` nozul, `0.2 mm` katman (maks. `0.26 mm`), **1 duvar**, `%2–%6` cubic infill (Griffin için `%3`), `infill anchor = 0`.
  - **Eclipson Cura 4.6.1 G-code'larından doğrudan çıkarılan değerler:** `0.25 mm` katman, **1 duvar (`0.4 mm`)**, `%0` infill (kanatta iç kaburga geometrisi), **`%53` flow**, `235°C` nozul, `55 mm/s` hız, `1 mm` retraction + `0.5 mm³` extra prime, `4 mm` brim (Model C V2 aileron'da `spiralize=True`).
- **Delik toleransı:** Spar kanallarında LW-PLA genleşmesi için OrcaSlicer `X-Y hole compensation ≈ 0.3 mm`.
- **Yapısal / yüksek ısı parçaları:**
  - Eclipson **PLA** (`FC_holder`, `Antenna_holder`, `Anchor_nuts`): `0.13 mm` katman, `%10` infill, `205°C`, `40 mm/s`, `6` alt / `4` üst katman, `4 mm` brim.
  - Eclipson **ABS** (`Motor_holder_L/R`): `0.13 mm` katman, `%10` infill, `250°C` nozul, `90°C` tabla, fan KAPALI, `40 mm/s`, `6` alt / `4` üst katman.
  - Motor yatakları **ABS / PC / PETG / G10 / Alüminyum**; kontrol boynuzları ve kanat kilitleri **PETG** (`%20–%40` infill, 2 duvar, 4 alt/üst); lastik/menteşeler **TPU / VarioShore TPU** veya CA menteşe.
  - **F-14 PDF dersi:** LW-PLA basılsa bile yük yoğunlaşan kök kanat bölümü (`Wing 1`) normal PLA öneriliyor; büyük gövdeler `210×210×240 mm` tablaya sığacak şekilde 2 parçaya bölünebilir.
- **Filament + yapıştırıcı:** İnce veya orta viskoziteli CA yapıştırıcı, M3 pirinç heat-set insert (`5–6 mm` yükseklik), `2×10` veya `5×3 mm` neodyum mıknatıs, `6×12×4 mm` rulman (hareketli pivotlar için).

## 4. `.rar` / `.7z` / Eclipson Arşivlerinden Eklenen Referanslar

| Model | Dosya | Doğrulanan Yapı ve Özellikler |
|---|---|---|
| **Titan Dynamics Quail** | `TITAN_QUAIL.rar` | `865 mm` açıklık, `19.2 dm²`, `MTOW 2.0 kg`, `NACA 25110`, `AR 3.33`, `L/D max = 7.4`, `1.1 Wh/km`, `55–85 km/s`, `-10°` sweep, `1× 10×500 mm` ana spar, `2× 4×300 mm` elevon menteşe, `2× 4×120 mm` stabilizatör |
| **Titan Talon V3** | `TITAN_TALON_V3.rar` | `2× 10×500 mm` ana spar, `4× 4×400 mm` kanat ucu/aileron menteşe, `1× 4×400 mm` ops. gövde taban, `2× 2×160 mm` V-tail + `2× 2×200 mm` menteşe |
| **Micro Talon** | `MICRO_TALON.rar` | `1× 8×500 mm` ana spar, `1× 4×420 mm` ikincil spar, `4× 2×200 mm` uç desteği, `2× 2×120 mm` V-tail menteşe |
| **Titan Falcon** | `TITAN_FALCON.rar` | `2× 12×1000 mm` ana spar, `2× 10×500 mm` kanat ucu, `4× 4×600 mm` aileron/flap, `2× 4×500 mm` hstab, `2× 4×160 mm` vstab, 30+ M3 insert, `5×3 mm` mıknatıs |
| **F-14 Twin 50mm EDF v1.5** | `F-14 Twin 50mm EDF v1.5.rar` | **52 STL** (22 gövde + 20 kanat + 10 taileron) + `F-14.blend` + 2 Cura profili + **`F-14 Build Guide.pdf` (9 sayfa, tam okundu)**: 3 konumlu kanat süpürme (`20°/55°/68°`), `62 mm` ball-joint link, 8× `6×12×4 mm` rulman, `2×10 mm` mıknatıs, 210×210×240 mm minimum tabla |
| **Eclipson E-VTOL-1** | `Eclipson E-VTOL-1 @world3dprint.zip` | **41 tekil STL** (`._*` macOS artıkları hariç) + 42 LW-PLA & 76 PLA/ABS G-code + `Scheme1.svg` (PDF yok). **4 burun seçeneği** (`Fus1`, `Fus1_cam`, `Fus1_pitot`, `Fus1_pitot+cam`; bbox ~`154×76×173–187 mm`), ayrı `FC_holder_30X30.stl` (`60.5×53.8×9.2 mm`) + `FC_clamp.stl`, `Camera_holder.stl` (`45.7×46.5×28.1 mm`), `VTX_holder.stl` (`15×37×12.5 mm`), `Pitot_tube_holder.stl`, `Antenna_holder.stl`, **ABS** `Motor_holder_L/R.stl` (`27.3×36.3×30.0 mm`) + `Motor_fairing_1/2` + `Spinner_1/2`, 3 parçalı kanat (`Wing_1/2/3 L/R`), `Elevon_1/2 L/R`, `VTP_B1/B2/T1/T2` |
| **Eclipson Model C V2** | `Eclipson Model C V2.zip` | **69 tekil STL** + 28 LW-PLA, 25 PLA ve 3 VarioShore TPU G-code + 3 A3 SVG çıkartma şeması (PDF yok). 5 parçalı gövde (`Fus1..5`, maks. Z≈`178.8 mm`), 4 parçalı kanat (`Wing1..4 L/R`), değiştirilebilir kanat ucu (`Winglet_1/2` veya `Wingtip_rounded_1`), `Anchor_nut_lower/top`, `Lock_1/2`, `TE_lock`, `Servo_holder_fus/Wing`, standart (`D25`/`D40`) ve **VarioShore TPU Tundra** tekerlekler |
| **Eclipson Cobra Jet / MXS-R V2** | `Eclipson Cobra jet.rar`, `Eclipson MXS-R V2.rar` | 39 / 65 STL, sadece baskı paketi (ayrı PDF yok) |
| **Falcon Mini** | `Falcon_Mini_@stl_zone.7z` | **WinRAR 7.23 ile çıkarıldı** (Windows `tar` açamıyor). Thingiverse `#3322535` (`turbi`, CC-BY 3.0). `56 cm` açıklık itici (pusher) PLA model: gövde `%100` infill / `0.2 mm` katman, kanat `1` duvar + iç infill=kaburga (`CCR10_*.gcode` dahil), içi boş aileron/elevator, 2× dikey fin (`derive_d/g.3mf`), 7 önizleme görseli |
| **Arşivdeki diğer paketler** | ZIP | `Eclipson Spitfire`, `Eclipson Helix`, `Eclipson_MX`, `F-16 80mm EDF`, `Concorde MK4`, `rc-gripen-50mm-edf-jet`, `flying-wing-fpv-drone`, `Super-Stingray`, `STL_SORATO_v1.0`, `AVIO PRINT J-3 CUB`, `Crow Racer 750`, `Copia di STL_MB339-v6`, `rc-airplane-scrappy-3d-print` |

> Not: Eclipson E-VTOL-1 ve Model C V2 paketlerinde resmi PDF kılavuz yoktur; yukarıdaki boyutlar doğrudan arşivdeki STL bounding-box ölçülerinden ve Cura G-code `;SETTING_3` bloklarından çıkarılmıştır.
