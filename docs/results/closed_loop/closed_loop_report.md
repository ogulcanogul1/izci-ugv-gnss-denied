# İZCİ Kapalı Döngü (Pure Pursuit) Görev Karşılaştırması

| Karar Kaynağı | Geçilen Kapı | Ortalama CTE (Rotadan Sapma) | Max CTE | Hedef Kapı Hatası | Görev Sonucu |
|---|---|---|---|---|---|
| **Noisy Odom (`/izci/odom_noisy`)** | 1/4 | 0.950 m | 2.539 m | 5.305 m | **FAIL** |
| **EKF Füzyonu (`/odometry/filtered`)** | **4/4** | **0.131 m** | **0.440 m** | **0.310 m** | **PASS** |

![Kapalı Döngü Görev Karşılaştırması](closed_loop_comparison.png)
