# İZCİ Taktik Keşif İKA — GNSS-Denied Konum Tahmin ve Kontrol Sistemi

Modern **C++17 (`rclcpp`, `Eigen3`, `tf2`) + Python 3 (`rclpy`)** hibrit mimarisiyle **ROS 2 Jazzy Jalisco + Gazebo Harmonic (`gz sim`) + `ros2_control` + `robot_localization` (15-Durumlu EKF)** üzerinde geliştirilmiş GNSS-Denied (GPS karartma altında) Dead-Reckoning ve Ataletsel-Odometrik Sensör Füzyonu platformu.

---

## Sistem Mimarisi

```mermaid
flowchart TD
    subgraph SIM["Gazebo Harmonic (gz sim)"]
        GZ_CTRL["gz_ros2_control<br/>(Tekerlek Aktuasyon & Encoder)"]
        GZ_IMU["Taktik MEMS IMU<br/>(100 Hz Noise + Bias)"]
        GZ_GT["OdometryPublisher<br/>(Sadece Hakem Ground Truth)"]
    end

    subgraph CPP["Cekirdek Katman (Modern C++17 / rclcpp)"]
        DIFF["izci_controller::DifferentialController<br/>(Eigen3 Ters Kinematik + RK2 Odometri + TF2)"]
        NOISY["izci_controller::NoisyOdometryNode<br/>(Artım Gurultusu + 6x6 Kovaryans + Arazi Kaymasi)"]
        KF1D["izci_localization::KalmanYawFilter<br/>(Sifirdan 1B Bayes/Kalman Filtresi)"]
        IMUREP["izci_localization::ImuRepublisher<br/>(Frame & Kovaryans Standartlastirici)"]
    end

    subgraph EKF_PKG["Sensor Fuzyonu"]
        EKF["robot_localization::ekf_node<br/>(15-Durumlu EKF, 50 Hz)"]
    end

    subgraph PY["Gorev & Analiz Katmani (Python 3 / rclpy)"]
        PATROL["izci_mission_eval::patrol_commander<br/>(figure8 / square / slalom)"]
        MAST["izci_mission_eval::tf_mast_inspector<br/>(TF2 Listener + GetTransform Servisi)"]
        EVAL["izci_mission_eval::gnss_denied_evaluator<br/>(3'lu Path + RMSE / CEP50 / Drift% + Grafik)"]
    end

    PATROL -->|/izci/cmd_vel| DIFF
    DIFF -->|/simple_velocity_controller/commands| GZ_CTRL
    GZ_CTRL -->|/joint_states| DIFF
    GZ_CTRL -->|/joint_states| NOISY
    GZ_IMU -->|/imu/out| KF1D
    GZ_IMU -->|/imu/out| IMUREP
    NOISY -->|/izci/odom_noisy| EKF
    IMUREP -->|/imu/ekf| EKF
    NOISY -->|/izci/odom_noisy| EVAL
    EKF -->|/odometry/filtered| EVAL
    GZ_GT -->|/izci/ground_truth/odom| EVAL
```

### Paket Yapısı (6 Paketli Hibrit Mimari)
| Paket | Derleme | Dil | Sorumluluk |
|---|---|---|---|
| `izci_msgs` | `ament_cmake` | `.srv` | `GetTransform.srv` ve `GetDriftReport.srv` özel servis arayüzleri |
| `izci_description` | `ament_cmake` | Xacro / SDF | Modüler İKA URDF, analitik atalet makroları, Gazebo Harmonic & `ros2_control` |
| `izci_controller` | `ament_cmake` | **C++17 + Eigen3** | `ros2_control` YAML, ters kinematik, RK2 odometri, stokastik arazi kayması, 10 GoogleTest |
| `izci_localization` | `ament_cmake` | **C++17** + YAML | Sıfırdan 1B Kalman filtresi (3 GoogleTest), `imu_republisher`, 15-durumlu EKF |
| `izci_mission_eval` | `ament_python` | **Python 3** | `patrol_commander`, `tf_mast_inspector`, `gnss_denied_evaluator`, 3 Pytest |
| `izci_bringup` | `ament_cmake` | Python Launch | Tek komutla tüm simülasyon, kontrol, EKF ve değerlendirme başlatıcı |

---

## İZCİ İKA Fiziksel Sabitleri
- **Şasi:** $0.500 \times 0.340 \times 0.140\text{ m}$, $8.0\text{ kg}$ (yerden yükseklik $0.040\text{ m}$)
- **Tahrik Tekerlekleri:** $r = 0.080\text{ m}$, $L = 0.390\text{ m}$, $\dot{\varphi}_{\max} = \pm 25.0\text{ rad/s}$
- **TF2 Ağacı:** `odom -> base_footprint -> base_link -> {wheel_left/right_link, caster_front/rear_link, imu_link, sensor_mast_link -> eo_camera_link}` (+ karşılaştırma dalı `odom -> base_footprint_noisy`)

---

## GNSS-Denied Arazi Benchmark Sonuçları (Asfalt vs. Gevşek Toprak)

**Senaryo:** `maneuver:=figure8`, `duration_sec:=20.0` (`ros2 launch izci_bringup izci_gnss_denied_sim.launch.py`)

| Arazi Profili | Mesafe | Noisy RMSE / Drift% / CEP50 | **EKF RMSE / Drift% / CEP50** | **RMSE İyileştirmesi** |
|---|---|---|---|---|
| **Asfalt Pist** (`asphalt_proving_ground.sdf`, $\mu=1.0$) | `11.97 m` | `0.920 m` / `18.18%` / `0.480 m` | **`0.097 m` / `0.57%` / `0.040 m`** | **`+89.5%`** |
| **Gevşek Toprak** (`loose_soil_terrain.sdf`, $\mu=0.35$) | `11.06 m` | `0.444 m` / `10.58%` / `0.189 m` | **`0.116 m` / `2.02%` / `0.098 m`** | **`+73.9%`** |

![Yörünge Karşılaştırması](docs/results/trajectory_comparison.png)
![Zamana Bağlı Konum Hatası](docs/results/error_over_time.png)

---

## Otomatik V&V (Verification & Validation) Senaryo Matrisi

Tek komutla (`python3 izci_mission_eval/scripts/run_vv_suite.py`) 4 ayrı Gazebo Harmonic parkurunda (3B 18.432 üçgenli sürekli engebeli mesh, Split-$\mu$ asimetrik asfalt/çamur pisti ve 3 saniyelik IMU arıza enjeksiyonu dahil) koşulan mühendislik doğrulama raporu ([vv_report.md](docs/results/vv_suite/vv_report.md)):

| ID | Senaryo | Parkur | Arıza Enjeksiyonu | ATE RMSE (Noisy → EKF) | Yaw RMSE (Noisy → EKF) | RPE (EKF) | Sonuç |
|---|---|---|---|---|---|---|---|
| **S1** | Düz Hızlanma & Ani Frenleme | `asphalt` | Yok | `0.331 m` → **`0.099 m`** | `11.38°` → **`1.45°`** | `0.0070 m` | **PASS** |
| **S2** | Yerinde 720° Saf Dönüş | `soil` | Yok | `0.064 m` → **`0.060 m`** | `82.08°` → **`1.32°`** | `0.0084 m` | **PASS** |
| **S3** | Split-$\mu$ Asimetrik Kayma | `split_mu` | Yok | `0.675 m` → `0.957 m` | `10.72°` → **`1.84°`** | `0.5543 m` | **FAIL (Limit)** |
| **S4** | 3B Engebeli Mesh + Devriye | `rough` (STL) | **3s IMU Kopması** | `2.338 m` → **`1.639 m`** | `47.16°` → **`37.01°`** | `0.0904 m` | **FAIL (Limit)** |

![V&V Suite 4-Panel Dashboard](docs/results/vv_suite/vv_dashboard.png)

---

## Kapalı Döngü (Pure Pursuit) Otonom Görev Karşılaştırması

Kombine sınav parkurunda (`mission_course.sdf`: Asfalt $\rightarrow$ Çamur $\mu=0.22$ $\rightarrow$ Çakıl Engebe $\rightarrow$ 4 Kapı) aynı **Pure Pursuit** rota takipçisi önce sadece tekerlek odometrisiyle, sonra EKF füzyonuyla koşturulmuştur ([closed_loop_report.md](docs/results/closed_loop/closed_loop_report.md)):

| Karar Kaynağı | Geçilen Kapı | Ortalama CTE (Rotadan Sapma) | Max CTE | Hedef Kapı Hatası | Görev Sonucu |
|---|---|---|---|---|---|
| **Noisy Odom (`/izci/odom_noisy`)** | `1 / 4` | `0.950 m` | `2.539 m` | `5.305 m` | **FAIL** |
| **EKF Füzyonu (`/odometry/filtered`)** | **`4 / 4`** | **`0.131 m`** | **`0.440 m`** | **`0.310 m`** | **PASS** |

![Kapalı Döngü Görev Karşılaştırması](docs/results/closed_loop/closed_loop_comparison.png)

> **V&V Mühendislik Değerlendirmesi (Sınır Analizi):**
> - **S1 & S2 (PASS):** EKF, 2 tam tur kaygan zemin dönüşünde yönelim hatasını `82.08°`'den `1.32°`'ye (%98.4 iyileştirme) düşürmüştür.
> - **S3 (Split-$\mu$ Sınırı):** EKF yönelimi `1.84°` ile korusa da, asimetrik çamur şeridinde tekerlek boyuna patinajı `vx` ölçümünü şişirdiği için konum hatası artmıştır (çözüm: görsel odometri / LiDAR odometrisi).
> - **S4 (3s IMU Kesintisi Sınırı):** 3 saniyelik IMU kopması boyunca EKF çökmeden/NaN üretmeden çalışmayı sürdürmüş ve gürültülü odometriden %30 daha iyi kalmıştır; ancak kesinti sırasında biriken mutlak yaw ofseti, manyetometre veya SLAM loop-closure olmadan gözlemlenemez (*unobservable state*) olduğu için geri alınamamıştır.

> **Mühendislik Notu:** EKF doğrulamasında iki gerçek dünya `robot_localization` tuzağı yakalanıp çözülmüştür:
> 1. MEMS ivmeölçer bias'ı (`0.05 m/s²`) çift entegrasyonla konumu patlattığı için 2B kara aracında `imu0` yalnızca jiroskop `vyaw` ile beslenmiştir.
> 2. `/izci/odom_noisy` mesajının `child_frame_id` alanı `base_footprint` olarak standartlaştırılmıştır (ayrı `base_footprint_noisy` kullanılması EKF'in kendi TF'i üzerinden pozitif geri besleme döngüsüne girmesine yol açar).

---

## Kurulum ve Çalıştırma

### 1. Derleme
```bash
source /opt/ros/jazzy/setup.bash
cd ~/izci_ws
colcon build --symlink-install
source ~/izci_ws/install/setup.bash
```

### 2. Tek Komutla GNSS-Denied Simülasyonu ve Devriye
```bash
ros2 launch izci_bringup izci_gnss_denied_sim.launch.py terrain:=soil maneuver:=figure8 use_rviz:=true
```
Desteklenen argümanlar:
- `terrain:=soil | asphalt`
- `maneuver:=figure8 | square | slalom | none`
- `use_ekf:=true | false`
- `use_rviz:=true | false`
- `duration_sec:=30.0`

### 3. Drift Raporu ve Grafik Üretimi
```bash
ros2 service call /izci/get_drift_report izci_msgs/srv/GetDriftReport "{save_plots: true, output_dir: '/home/<kullanici>/izci_ws/src/izci_ugv/docs/results'}"
```

### 4. Birim Testleri (`colcon test` + `pytest`)
```bash
colcon test --packages-select izci_controller izci_localization --event-handlers console_direct+
pytest -v src/izci_ugv/izci_mission_eval/test/test_tf_mast_inspector.py src/izci_ugv/izci_mission_eval/test/test_gnss_denied_evaluator.py
```

---

## Genişleme Yol Haritası (Kurs 2 & 3)
- **SLAM Katmanı:** 2D/3D LiDAR + `slam_toolbox` ile `map -> odom` döngü kapama (loop closure)
- **Otonom Navigasyon:** Nav2 (`BT Navigator`, `DWB/MPPI Controller`, Costmap2D) entegrasyonu
- **Gerçek Donanım:** `is_sim:=false` ile CAN-Bus / STM32 `ros2_control` donanım arayüzü
