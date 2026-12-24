# İHA Malzeme Özellikleri ve Tasarım Limitleri

Bu değerler tipik ön boyutlandırma referanslarıdır. Üretici veri sayfası (datasheet) ve baskı yönü/anizotropi farklılıkları gerçek dayanımı değiştirebilir; nihai parça doğrulamasında **gerçek malzeme testi** veya kupon testi esas alınır.

## 1. Mekanik Özellikler Tablosu

| Malzeme | Yoğunluk $\rho$ (kg/m³) | Elastisite Modülü $E$ (GPa) | Akma / Tasarım Mukavemeti $\sigma$ (MPa) | Tipik Kullanım | Önerilen Min. FoS |
|---|---:|---:|---:|---|---:|
| Karbon Fiber Tüp (UD/Pultruded, eksenel) | 1550 | 130 – 150 | 900 – 1200 | Ana kanat spar, uzun boom | 2.0 |
| Karbon Fiber Plaka (3K dokuma, 0/90°) | 1500 | 60 – 75 | 400 – 550 | Multirotor gövde/kol, motor yatağı | 2.0 |
| Alüminyum 6061-T6 | 2700 | 69 | 240 – 276 | CNC braket, motor mount, iniş takımı | 1.5 |
| Alüminyum 7075-T6 | 2810 | 71.7 | 450 – 503 | Yüksek yük mafsal/hub | 1.5 |
| PETG (3B baskı, XY düzlemi) | 1270 | 2.1 | 40 – 50 | Gövde kapağı, sensör yuvası, hafif braket | 2.5 |
| PETG (3B baskı, Z katman yönü) | 1270 | 1.8 | 18 – 25 | Katman yönünde yük taşıyan parçalar | 3.0 |
| PLA+ (3B baskı, XY düzlemi) | 1240 | 2.8 – 3.2 | 48 – 55 | Prototip kalıp, düşük sıcaklık parçaları | 2.5 |
| LW-PLA (köpüklü, ~%50 akış) | 550 – 700 | 0.8 – 1.2 | 12 – 18 | Sabit kanat dış kabuk (spar ile birlikte) | 3.0 |
| Balsa (orta sert) | 160 | 3.0 – 3.5 | 15 – 20 | Sabit kanat kaburga, dolgu | 2.5 |
| Huş Kontrplak (Aircraft grade) | 680 | 10 – 12 | 45 – 60 | Firewall, motor duvarı, spar kutusu | 2.0 |

## 2. Tipik Yük Faktörleri ($n$)

- **Hafif/keşif multirotor:** `n = 2.0 – 2.5` (normal manevra), kol hesabı için tepe itki × `1.5` dinamik emniyet.
- **Çevik/FPV multirotor:** `n = 4.0 – 6.0`.
- **Sabit kanat (hafif sivil/eğitim):** `n = 3.0 – 4.0` (pozitif), `-1.5` (negatif).
- **Sabit kanat (hızlı/akrobasi):** `n = 4.5 – 6.0`.

## 3. Sabit Kanat ve Multirotor Pratik Tasarım Kuralları

- **Karbon tüp burkulma/ezilme:** İnce cidarlı borular (`OD/wall > 15`) kelepçe altında kolay ezilir; bağlantı noktalarına iç maça/alüminyum burç veya reçine dolgusu koy.
- **3B baskı ısı sınırı:** PLA/PLA+ güneş altında (50-55 °C) ve sıcak motor/ESC yakınında yumuşar; motor yatağında **PETG/ASA/PA-CF/Alüminyum/G10** tercih et.
- **Sehim sınırı:** Kanat spar ucunda $\delta_{\max} \le 0.05 L_{\text{yarım}}$ hedefle.
- **Rüzgar payı:** Sabit kanat seyir hızı, beklenen maksimum sürekli rüzgarın en az **1.5 katı** olmalıdır ki eve dönüşte (RTH) geri sürüklenmesin.
