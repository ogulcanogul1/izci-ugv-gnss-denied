# İZCİ Taktik Keşif İKA — GNSS-Denied Lokalizasyon ve Otonom Kontrol Sistemi

<p align="center">
  <a href="README.en.md"><strong>🇬🇧 English Documentation</strong></a> •
  <a href="#sistem-mimarisi">Mimari</a> •
  <a href="#kapalı-döngü-pure-pursuit-otonom-görev-karşılaştırması">Kapalı Döngü Sonuçları</a> •
  <a href="#otomatik-vv-doğrulama-matrisi">V&V Matrisi</a> •
  <a href="#kurulum-ve-çalıştırma">Hızlı Başlangıç</a>
</p>

<p align="center">
  <img alt="ROS 2 Jazzy" src="https://img.shields.io/badge/ROS_2-Jazzy_Jalisco-22314E?logo=ros&logoColor=white"/>
  <img alt="Gazebo Harmonic" src="https://img.shields.io/badge/Gazebo-Harmonic-FF6F00"/>
  <img alt="C++17" src="https://img.shields.io/badge/C%2B%2B-17_(Eigen3)-00599C?logo=cplusplus&logoColor=white"/>
  <img alt="Python 3" src="https://img.shields.io/badge/Python-3_(rclpy)-3776AB?logo=python&logoColor=white"/>
  <img alt="License MIT" src="https://img.shields.io/badge/License-MIT-green"/>
</p>

**ROS 2 Jazzy + Gazebo Harmonic (`gz sim`) + `ros2_control` + `robot_localization` (15-Durumlu EKF)** üzerinde **Modern C++17 + Python 3** hibrit mimarisiyle geliştirilmiş; **GNSS-Denied (GPS karartma altında) dead-reckoning, ataletsel-odometrik sensör füzyonu, kapalı döngü rota takibi ve otomatik V&V doğrulama** platformu.

---

## Öne Çıkan Mühendislik Özellikleri

- **8 Paketli Modüler v2.0 Mimarisi:** v1.0 paketlerini (`izci_msgs`, `izci_description`, `izci_controller`, `izci_localization`, `izci_mission_eval`, `izci_bringup`) geriye dönük uyumu bozmadan **`izci_mapping`** ve **`izci_navigation`** ile genişletir.
- **v2.0 SLAM, Yol Planlama ve BehaviorTree.CPP v4.5+ Yığını:**
  - **360° 2D GPU LiDAR + `twist_mux` + C++17 `LifecycleNode` Emniyet Kalkanı** (hız-ölçekli tehlike halkalı `SafetyMonitorNode`).
  - **Sıfırdan C++17 Log-Odds Occupancy Grid Mapper** (8-oktant Bresenham + ters sensör modeli) ile birlikte `nav2_map_server`, `nav2_amcl` ve `slam_toolbox` (Jazzy Lifecycle + Loop Closure).
  - **Özel `nav2_core` C++17 Pluginleri:** `izci_navigation::GridSearchPlanner` (Octile sezgiselli BFS / Dijkstra / A\*) ve `izci_navigation::TacticalPurePursuitController` (eğrilik/maliyet regülasyonu + ileri yay çarpışma kontrolü); `SmacPlanner2D`, `RPP` ve `MPPI` ile kıyaslanabilir.
  - **BehaviorTree.CPP v4.5+ & Tek-Konteyner Nav2:** `nav2_container` (`ComponentManagerIsolated`) içinde `PipelineSequence` + `RoundRobin` kurtarma + özel `<InspectTargetMast>` ve `<CheckSlipCondition>` düğümleri ve `OnProcessExit` olay güdümlü `izci_tactical_autonomy.launch.py`.
- **Sıfırdan Çekirdek Matematik + Endüstri Standardı Füzyon:** Çalışma zamanı parametre doğrulamalı `Eigen3` ters kinematik, Orta Nokta (RK2) tekerlek odometrisi, $6\times 6$ kovaryanslı stokastik arazi kayması simülatörü, sıfırdan 1B Bayes/Kalman filtresi ve ayarlanmış 15-durumlu `robot_localization` EKF.
- **Kapalı Döngü Pure Pursuit Görev Kanıtı:** Kombine sınav parkurunda (Asfalt $\rightarrow$ Çamur $\rightarrow$ Çakıl Engebe $\rightarrow$ 4 Kapı) aynı otonom kontrolcüyle: **Noisy Odometri başarısız (`1/4` kapı, `5.31 m` hedef hatası)** olurken **EKF başarılı (`4/4` kapı, `0.31 m` hedef hatası, `0.13 m` ortalama rotadan sapma)** olmuştur.
- **Otomatik V&V Test Harness & CI:** 18.432 üçgenli 3B sürekli engebeli arazi mesh'i, Split-$\mu$ (asfalt/çamur) pisti ve 3 saniyelik canlı IMU arıza enjeksiyonunu içeren 4 senaryolu V&V runner, **13 C++ GoogleTest + 5 Python Pytest** birim testi ve GitHub Actions CI.

---

## Sistem Mimarisi

```mermaid
flowchart TD
    subgraph SIM["Gazebo Harmonic (gz sim)"]
        GZ_CTRL["gz_ros2_control<br/>(Tekerlek Aktuasyon & Encoder)"]
        GZ_IMU["Taktik MEMS IMU<br/>(100 Hz Gaussian Gurultu + Bias)"]
        GZ_GT["OdometryPublisher<br/>(Yalnizca Hakem Ground Truth)"]
    end

    subgraph CPP["Cekirdek Katman (Modern C++17 / rclcpp)"]
        DIFF["izci_controller::DifferentialController<br/>(Eigen3 Ters Kinematik + RK2 Odometri + TF2)"]
        NOISY["izci_controller::NoisyOdometryNode<br/>(Artim Gurultusu + 6x6 Kovaryans)"]
        KF1D["izci_localization::KalmanYawFilter<br/>(1B Bayes/Kalman Filtresi)"]
        IMUREP["izci_localization::ImuRepublisher<br/>(Frame Standartlastirici + Ariza Enjeksiyonu)"]
    end

    subgraph EKF_PKG["Sensor Fuzyonu"]
        EKF["robot_localization::ekf_node<br/>(15-Durumlu EKF, 50 Hz)"]
    end

    subgraph PY["Otonomi & V&V Katmani (Python 3 / rclpy)"]
        PP["izci_mission_eval::pure_pursuit_follower<br/>(Kapali Dongu Rota Takipcisi)"]
        PATROL["izci_mission_eval::patrol_commander<br/>(Acik Dongu V&V Manevralari)"]
        MAST["izci_mission_eval::tf_mast_inspector<br/>(TF2 Listener + GetTransform Servisi)"]
        EVAL["izci_mission_eval::gnss_denied_evaluator<br/>(ATE / Yaw RMSE / RPE / NEES + Grafik)"]
    end

    PP -->|/izci/cmd_vel| DIFF
    PATROL -->|/izci/cmd_vel| DIFF
    DIFF -->|/simple_velocity_controller/commands| GZ_CTRL
    GZ_CTRL -->|/joint_states| DIFF
    GZ_CTRL -->|/joint_states| NOISY
    GZ_IMU -->|/imu/out| KF1D
    GZ_IMU -->|/imu/out| IMUREP
    NOISY -->|/izci/odom_noisy| EKF
    IMUREP -->|/imu/ekf| EKF
    EKF -->|/odometry/filtered| PP
    EKF -->|/odometry/filtered| EVAL
    NOISY -->|/izci/odom_noisy| EVAL
    GZ_GT -->|/izci/ground_truth/odom| EVAL
```

### İZCİ İKA Fiziksel Sabitleri
| Parametre | Değer | Açıklama |
|---|---|---|
| Şasi Boyutları & Kütle | `0.500 × 0.340 × 0.140 m`, `8.0 kg` | Alçak profilli zırhlı gövde, `0.040 m` yerden yükseklik |
| Tahrik Tekerlekleri | $r = 0.080\text{ m}$, $L = 0.390\text{ m}$ | Hız kontrollü (`±25.0 rad/s` güvenlik doyumu) |
| TF2 Çerçeve Ağacı | `odom → base_footprint → base_link → {tekerlekler, caster, imu_link, sensor_mast_link → eo_camera_link}` | + Paralel karşılaştırma dalı `odom → base_footprint_noisy` |

---

## Kapalı Döngü (Pure Pursuit) Otonom Görev Karşılaştırması

Kombine sınav parkurunda (`mission_course.sdf`: Asfalt $\mu=0.90$ $\rightarrow$ Çamur $\mu=0.22$ $\rightarrow$ Çakıl Engebe $\mu=0.40$ $\rightarrow$ 4 Kapı), aynı **Pure Pursuit** rota takipçisi önce sadece tekerlek odometrisiyle, sonra EKF füzyonuyla koşturulmuştur ([tam rapor](docs/results/closed_loop/closed_loop_report.md)):

| Karar Kaynağı | Geçilen Kapı | Ortalama CTE (Rotadan Sapma) | Max CTE | Hedef Kapı Hatası | Görev Sonucu |
|---|---:|---:|---:|---:|:---:|
| **Noisy Odometri** (`/izci/odom_noisy`) | `1 / 4` | `0.950 m` | `2.539 m` | `5.305 m` | **FAIL** |
| **15-Durumlu EKF** (`/odometry/filtered`) | **`4 / 4`** | **`0.131 m`** | **`0.440 m`** | **`0.310 m`** | **PASS** |

<p align="center">
  <img src="docs/results/closed_loop/closed_loop_comparison.png" alt="Kapalı Döngü Görev Karşılaştırması" width="85%"/>
</p>

---

## Açık Döngü Arazi Benchmark Sonuçları (Asfalt vs. Gevşek Toprak)

20 saniyelik `figure8` manevrasında sadece tekerlek odometrisi ile 15-durumlu EKF karşılaştırması:

| Arazi Profili | Mesafe | Noisy RMSE / Drift% / CEP50 | **EKF RMSE / Drift% / CEP50** | **RMSE İyileştirmesi** |
|---|---:|---|---|---:|
| **Asfalt Pist** ($\mu=1.0$) | `11.97 m` | `0.920 m` / `18.18%` / `0.480 m` | **`0.097 m` / `0.57%` / `0.040 m`** | **`+89.5%`** |
| **Gevşek Toprak** ($\mu=0.35$) | `11.06 m` | `0.444 m` / `10.58%` / `0.189 m` | **`0.116 m` / `2.02%` / `0.098 m`** | **`+73.9%`** |

<p align="center">
  <img src="docs/results/trajectory_comparison.png" alt="Yörünge Karşılaştırması" width="49%"/>
  <img src="docs/results/error_over_time.png" alt="Zamana Bağlı Konum Hatası" width="49%"/>
</p>

---

## Otomatik V&V Doğrulama Matrisi

`python3 izci_mission_eval/scripts/run_vv_suite.py` ile 4 izole parkurda (18.432 üçgenli 3B sürekli arazi STL mesh'i, Split-$\mu$ asfalt/çamur pisti ve 3 saniyelik canlı IMU kopması dahil) koşulan sonuçlar ([tam V&V raporu](docs/results/vv_suite/vv_report.md)):

| ID | Senaryo | Parkur | Arıza Enjeksiyonu | ATE RMSE (Noisy → EKF) | Yaw RMSE (Noisy → EKF) | RPE (EKF) | Mean NEES | Sonuç |
|---|---|---|---|---|---|---:|---:|:---:|
| **S1** | Düz Hızlanma & Fren | `asphalt` | Yok | `0.331 m` → **`0.099 m`** | `11.38°` → **`1.45°`** | `0.0070 m` | `0.01` | **PASS** |
| **S2** | Yerinde 720° Saf Dönüş | `soil` | Yok | `0.064 m` → **`0.060 m`** | `82.08°` → **`1.32°`** | `0.0084 m` | `0.00` | **PASS** |
| **S3** | Split-$\mu$ Asimetrik Kayma | `split_mu` | Yok | `0.675 m` → `0.957 m` | `10.72°` → **`1.84°`** | `0.5543 m` | `1.24` | **FAIL (Sınır)** |
| **S4** | 3B Engebeli Mesh + Devriye | `rough` (STL) | **3s IMU Kopması** | `2.338 m` → **`1.639 m`** | `47.16°` → **`37.01°`** | `0.0904 m` | `0.04` | **FAIL (Sınır)** |

<p align="center">
  <img src="docs/results/vv_suite/vv_dashboard.png" alt="V&V 4 Panelli Dashboard" width="92%"/>
</p>

> **V&V Fiziksel Sınır Değerlendirmesi:**
> - **S1 & S2 (PASS):** EKF, kaygan zemindeki 720° dönüşte yönelim hatasını **%98.4** (`82.08° → 1.32°`) azaltmış ve tutarlı kovaryans (`NEES ≤ 2.0`) üretmiştir.
> - **S3 (Split-$\mu$ Sınırı):** EKF yönelimi `1.84°` ile korusa da çamur şeridindeki boyuna patinaj tekerlek `vx` hızını şişirmiştir (çözüm: görsel / LiDAR odometrisi).
> - **S4 (IMU Kopması Sınırı):** 3 saniyelik IMU kesintisinde EKF çökmeden/NaN üretmeden çalışmaya devam etmiş ve gürültülü odometriden %30 daha iyi kalmıştır; ancak kesinti sırasında biriken mutlak yaw ofseti manyetometre veya SLAM loop-closure olmadan geri alınamaz (*unobservable state*).

---

## Kurulum ve Çalıştırma

### 1. Derleme
```bash
source /opt/ros/jazzy/setup.bash
cd ~/izci_ws
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source ~/izci_ws/install/setup.bash
```

### 2. Kapalı Döngü Otonom Görev (RViz2 ile Canlı İzleme)
```bash
# EKF karar kaynağı (4/4 kapı PASS)
ros2 launch izci_bringup izci_mission_course.launch.py odom_source:=ekf use_rviz:=true

# Noisy tekerlek karar kaynağı (1/4 kapı FAIL)
ros2 launch izci_bringup izci_mission_course.launch.py odom_source:=noisy use_rviz:=true
```

### 3. Açık Döngü Arazi Simülasyonları
```bash
# terrain: asphalt | soil | split_mu | rough   |   maneuver: figure8 | square | slalom | straight_brake | spin_720 | none
ros2 launch izci_bringup izci_gnss_denied_sim.launch.py terrain:=soil maneuver:=figure8 use_rviz:=true
```

### 4. Otomatik Birim Testleri ve V&V Suite
```bash
# C++17 GoogleTest (13 test: kinematik, RK2 odometri, arazi kayması, 1B Kalman)
colcon test --packages-select izci_controller izci_localization --event-handlers console_direct+

# Python Pytest (5 test: TF2 kule servisi, V&V metrikleri, Pure Pursuit)
pytest -v src/izci_ugv/izci_mission_eval/test/test_tf_mast_inspector.py \
          src/izci_ugv/izci_mission_eval/test/test_gnss_denied_evaluator.py \
          src/izci_ugv/izci_mission_eval/test/test_pure_pursuit.py

# 4 senaryolu tam Gazebo V&V Test Suite (v1.0)
python3 src/izci_ugv/izci_mission_eval/scripts/run_vv_suite.py

# Tek Komutla Tüm v2.0 V&V Testleri (33 C++ GTest + 7 Python Pytest + Headless Gazebo SLAM & Barikat V&V)
python3 src/izci_ugv/izci_mission_eval/scripts/run_nav_vv_suite.py --scenario ALL --with-unit-tests

# Etkileşimli GUI Otonomi (Gazebo + AMCL + Nav2 + RViz2)
ros2 launch izci_bringup izci_tactical_autonomy.launch.py

# Gerçek Saha Proving Ground Test Matrisi (PG-1..PG-6 + PG-FULL)
python3 src/izci_ugv/izci_mission_eval/scripts/run_proving_ground.py --scenario ALL
# Tek senaryoyu RViz2 ile canlı izlemek için:
python3 src/izci_ugv/izci_mission_eval/scripts/run_proving_ground.py --scenario PG-5 --rviz
```

---

## v2.0 Otonom SLAM & Nav2 V&V Sonuçları

| Senaryo | Hedefler | Mesafe | SLAM / AMCL ATE RMSE | Saf Odom ATE RMSE | Min Engel Payı | Çarpışma | Sonuç |
|---|---|---|---|---|---|---|---|
| **V2-S1:** Çamur Şeridi (`mu=0.22`) SLAM Loop Closure | `6/6` | `45.004 m` | **`0.1064 m`** | `0.9441 m` | `0.2416 m` | `0` | **PASS** |
| **V2-S3:** Dinamik Barikat & Alternatif Rota (`0.72 m` Kapı) | `1/1` | `9.758 m` | **`0.0537 m`** | `0.4197 m` | `0.3085 m` | `0` | **PASS** |

<p align="center">
  <img src="docs/results/nav_vv/vv_nav_dashboard.png" alt="IZCI v2.0 V&V Paneli" width="650"/>
</p>

Ölçülen tüm metrikler ve senaryo bazlı JSON/Markdown raporları otomatik olarak [`docs/results/nav_vv/`](docs/results/nav_vv/) altına kaydedilir.

---

## Proving Ground Saha Test Matrisi (`PG-1`–`PG-6` & `PG-FULL`)

[`worlds/proving_ground.sdf`](izci_description/worlds/proving_ground.sdf) üzerinde `run_proving_ground.py` ile koşturulan kapsamlı saha senaryoları ([tam rapor](docs/results/proving_ground/proving_ground_report.md)):

| Senaryo | Hedef | Replan | Kurtarma | Max Eğim | ATE (m) | Çarpışma | Sonuç |
|---|---|---|---|---|---|---|---|
| **PG-1:** Dar Kapı + Dinamik Barikat | `1/1` | `4` | `0` | `0.0°` | `0.101` | `0` | **PASS** |
| **PG-2:** Çıkmaz Sokak Tuzağı & Geri Çıkış | `3/3` | `0` | `0` | `0.0°` | `0.099` | `0` | **PASS** |
| **PG-3:** Çamur Şeridi (`mu=0.20`) + Slalom | `3/3` | `0` | `0` | `1.32°` | `0.085` | `0` | **PASS** |
| **PG-4:** 4.2° Rampa Tırmanma, Plato & İniş | `4/4` | `0` | `0` | `4.31°` | `0.482` | `0` | **PASS** |
| **PG-5:** Hareketli Araç Çapraz Geçişi | `2/2` | `0` | `0` | `0.0°` | `0.478` | `0` | **PASS** |
| **PG-6:** Güvenlik Kalkanı (`SafetyMonitor` Acil Fren) | `0/1` *(kilitli duruş)* | `0` | `5` | `0.0°` | `0.060` | `0` | **PASS** |
| **PG-FULL:** Entegre Tam Parkur | `7/10` | `5` | `40` | `2.82°` | `3.876` | `0` | **FAIL** |

<p align="center">
  <img src="docs/results/proving_ground/proving_ground_dashboard.png" alt="IZCI Proving Ground Dashboard" width="750"/>
</p>

> **Mühendislik Notu:** 6 izole saha testinin tamamı `0` çarpışmayla **PASS** almıştır. `PG-FULL` turunda araç ilk 7 hedefi geçtikten sonra çamur şeridinden biriken konum kayması (`ATE 3.876 m`) + `inflation_radius: 0.55 m` + 2D LiDAR'ın aşağı eğimli inişte korkuluğu `0.35 m` mesafede görmesi nedeniyle `HEDEF 8/10`'da kurtarma döngüsüne girerek `0` çarpışmayla zaman aşımında kalmıştır.
