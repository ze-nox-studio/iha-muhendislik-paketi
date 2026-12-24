# İHA Uçuş Performansı Formülleri ve Tipik Sınırlar

## 1. Sabit Kanat Temel Denklemleri

- **Stall hızı:** $V_{\text{stall}} = \sqrt{\frac{2W}{\rho S C_{L,\max}}}$
- **En iyi $L/D$ (en uzun menzil) koşulu:** $C_L = \sqrt{C_{D0} / k}$, $k = \frac{1}{\pi e AR}$
- **En düşük güç (en uzun havada kalma) koşulu:** $C_L = \sqrt{3 C_{D0} / k}$ ($V_{\min P} \approx 0.76 \, V_{L/D,\max}$)
- **Tırmanış hızı:** $RC = \frac{P_{\text{available}} - P_{\text{required}}}{W}$
- **Birim mesafe enerji:** $\text{Wh/km} = \frac{P_{\text{elec}}}{3.6 \cdot V_{\text{ground}}}$
- **Arşiv kıyaslamaları (`archive_benchmarks.md`):** Avenger `~1.5 Wh/km`, Griffin GX1-A `~1.1 Wh/km`.

## 2. Multirotor Temel Denklemleri

- **İdeal aktüatör disk indüklenmiş hızı:** $v_h = \sqrt{\frac{T}{2 \rho A_{\text{disk}}}}$
- **İdeal hover gücü:** $P_{\text{ideal}} = T \cdot v_h$, gerçek elektrik gücü $P_{\text{elec}} = \frac{P_{\text{ideal}}}{FM \cdot \eta_{\text{elec}}} + P_{\text{avionics}}$ (tipik *Figure of Merit* $FM \approx 0.55-0.68$, motor+ESC $\eta \approx 0.72-0.82$).
- **Rüzgarda/ileri uçuşta toplam kuvvet:** $T = \sqrt{W^2 + D^2}$, eğim $\theta = \arctan(D/W)$.

## 3. Güvenli Rezerv Kuralları

- **LiPo:** Nominal kapasitenin en fazla `%80`'i kullanılır, görev sonu iniş/RTH rezervi en az `%20`.
- **Li-Ion:** Nominal kapasitenin `%85`'i (hücre başı 3.0–3.2 V altına inmeden).
- **Soğuk hava:** 0 °C civarında kullanılabilir pil kapasitesinde `%10–%20` düşüş varsay.
