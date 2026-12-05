# İZCİ UGV — Automated V&V (Verification & Validation) Report

| ID | Senaryo | Arazi | Arıza Enjeksiyonu | Mesafe | ATE RMSE (Noisy → EKF) | Yaw RMSE (Noisy → EKF) | RPE (EKF) | Mean NEES | Sonuç |
|---|---|---|---|---|---|---|---|---|---|
| **S1** | Straight & Brake (Asphalt) | `asphalt` | None | 3.89 m | 0.331 m → **0.099 m** | 11.38° → **1.45°** | 0.0070 m | 0.01 | **PASS** |
| **S2** | In-Place 720 deg Spin (Loose Soil) | `soil` | None | 0.00 m | 0.064 m → **0.060 m** | 82.08° → **1.32°** | 0.0084 m | 0.00 | **PASS** |
| **S3** | Split-Mu Asymmetric Slip (Asphalt/Mud) | `split_mu` | None | 5.12 m | 0.675 m → **0.957 m** | 10.72° → **1.84°** | 0.5543 m | 1.24 | **FAIL** |
| **S4** | 3D Rolling Mesh + 3s IMU Dropout | `rough` | 3s IMU Dropout | 14.03 m | 2.338 m → **1.639 m** | 47.16° → **37.01°** | 0.0904 m | 0.04 | **FAIL** |

![V&V Dashboard](vv_dashboard.png)
