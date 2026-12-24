# İHA Kablolama, İlk Kurulum ve Uçuş Öncesi Kontrol Listesi

## 1. Kablo ve Konnektör Seçim Özeti

| Toplam Sürekli Akım | Önerilen Ana Pil Kablosu | Konnektör | Not |
|---:|---:|---|---|
| ≤ 25 A | 16 AWG | XT30 / XT60 | Hafif sabit kanat / mini quad |
| 26 – 45 A | 14 AWG | XT60 | Orta boy 4S-6S |
| 46 – 65 A | 12 AWG | XT60 / XT90 | Güçlü 6S veya 7-10" multirotor |
| > 65 A | 10 AWG | XT90-S (anti-spark) | Ağır yük multirotor |

- Pil kablosu mümkün olduğunca kısa tutulur; uzun kablo voltaj çökmesi (voltage sag) ve yüksek indüktans üretir.
- ESC girişlerine düşük ESR elektrolitik kapasitör (ör. 35V 470–1000 µF, 6S için mutlaka 35V+) eklemek voltaj sıçramalarını bastırır.

## 2. Sıfırdan İlk Çalıştırma Kapıları (Fail-Early)

1. **Multimetre Kısa Devre Testi:** Pil takılmadan XT60/XT90 uçları arasında süreklilik (bip) olmamalı; kapasitör şarjı yüzünden bir anlık bip normaldir.
2. **Smoke Stopper ile İlk Güç:** İlk enerji vermede mutlaka akım sınırlı smoke stopper kullan.
3. **Pervanesiz Motor Yön ve Sıra Testi:** ArduPilot / INAV / Betaflight üzerinde her motoru tek tek döndürüp numaralandırmasını ve dönüş yönünü doğrula.
4. **Sensör ve Radyo Kalibrasyonu:** İvmeölçer, pusula (manyetik alan/motorlardan uzak dışarıda), radyo kumanda çubuk yönleri ve failsafe (RTH / motor kesme) test edilir.
5. **Ağırlık Merkezi (CG) Kontrolü:**
   - Sabit kanat: `%25–%33 MAC` aralığında (hafif burun ağır olması kuyruk ağır olmasından güvenlidir).
   - Multirotor: Batarya kaydırılarak `CG`, motor geometrik merkezinin olabildiğince yakınında tutulur.
6. **İlk Uçuş:** Rüzgarın sakin (< 4 m/s) olduğu açık alanda; multirotor'da alçak 1 m hover testi (20 sn, motor sıcaklığı kontrolü), sabit kanatta önce motorsuz süzülme testi (glide test) yapılır.

## 3. Google Drive Referans Arşivinden Alınacaklar

Kullanıcının Google Drive arşivinde eski İHA projeleri varsa şu dosyalar özellikle incelenmelidir:
- Önceki BOM / parça listesi tabloları (`.xlsx`, `.csv`, `.pdf`)
- Kullanılan motor/pervane itki test verileri (`.csv`, `.pdf`, ekran görüntüleri)
- CAD montaj / kanat profili dosyaları (`.step`, `.stl`, `.dxf`, `.dat` airfoil)
- Eski uçuş günlükleri (`.bin`, `.tlog`) veya ArduPilot `.param` dosyaları
- Rüzgar / statik test raporları
