# İZCİ Tactical Reconnaissance UGV — GNSS-Denied Localization & Autonomous Control

<p align="center">
  <a href="README.tr.md"><strong>🇹🇷 Türkçe Dokümantasyon</strong></a> •
  <a href="#system-architecture">Architecture</a> •
  <a href="#closed-loop-autonomous-mission-noisy-vs-ekf">Closed-Loop Results</a> •
  <a href="#automated-vv-verification--validation-matrix">V&V Matrix</a> •
  <a href="#quick-start">Quick Start</a>
</p>

<p align="center">
  <img alt="ROS 2 Jazzy" src="https://img.shields.io/badge/ROS_2-Jazzy_Jalisco-22314E?logo=ros&logoColor=white"/>
  <img alt="Gazebo Harmonic" src="https://img.shields.io/badge/Gazebo-Harmonic-FF6F00"/>
  <img alt="C++17" src="https://img.shields.io/badge/C%2B%2B-17_(Eigen3)-00599C?logo=cplusplus&logoColor=white"/>
  <img alt="Python 3" src="https://img.shields.io/badge/Python-3_(rclpy)-3776AB?logo=python&logoColor=white"/>
  <img alt="License MIT" src="https://img.shields.io/badge/License-MIT-green"/>
</p>

A production-structured, **hybrid Modern C++17 + Python 3** Unmanned Ground Vehicle (UGV) stack built on **ROS 2 Jazzy + Gazebo Harmonic (`gz sim`) + `ros2_control` + `robot_localization` (15-state EKF)** for **GNSS-denied dead-reckoning, inertial-odometric sensor fusion, closed-loop path following, and automated V&V testing**.

---

## Key Engineering Highlights

- **8-Package Modular v2.0 Architecture:** Extends v1.0 (`izci_msgs`, `izci_description`, `izci_controller`, `izci_localization`, `izci_mission_eval`, `izci_bringup`) with **`izci_mapping`** and **`izci_navigation`** — zero regression to v1.0 launches.
- **v2.0 SLAM, Planning & BehaviorTree.CPP v4.5+ Stack:**
  - **360° 2D GPU LiDAR + `twist_mux` + C++17 `LifecycleNode` Safety Shield** (`SafetyMonitorNode` with speed-scaled danger zones).
  - **From-Scratch C++17 Log-Odds Occupancy Grid Mapper** (8-octant Bresenham + inverse sensor model) alongside `nav2_map_server`, `nav2_amcl`, and `slam_toolbox` (Jazzy Lifecycle + Loop Closure).
  - **Custom `nav2_core` C++17 Plugins:** `izci_navigation::GridSearchPlanner` (BFS / Dijkstra / A\* with Octile heuristic) and `izci_navigation::TacticalPurePursuitController` (curvature/cost regulation + forward arc collision check), benchmarked alongside `SmacPlanner2D`, `RPP`, and `MPPI`.
  - **BehaviorTree.CPP v4.5+ & Single-Container Nav2:** `PipelineSequence` + `RoundRobin` recovery + custom `<InspectTargetMast>` & `<CheckSlipCondition>` BT nodes inside `nav2_container` (`ComponentManagerIsolated`), plus deterministic `OnProcessExit` orchestration (`izci_tactical_autonomy.launch.py`).
- **From-Scratch Core Math + Industry Stack:** Custom `Eigen3` inverse kinematics with runtime parameter validation, RK2 midpoint wheel odometry, stochastic terrain-slip model with $6\times 6$ covariance, 1D Bayes/Kalman yaw filter, and tuned 15-state `robot_localization` EKF.
- **Closed-Loop Pure Pursuit Validation:** Proven mission-level impact on a multi-surface course (asphalt $\rightarrow$ mud $\rightarrow$ gravel $\rightarrow$ 4 gates): **Noisy odometry fails (`1/4` gates, `5.31 m` goal error)** while **EKF passes (`4/4` gates, `0.31 m` goal error, `0.13 m` mean CTE)**.
- **Automated V&V Suite & CI:** 4-scenario Gazebo test harness (including an 18,432-triangle 3D rolling terrain mesh, split-$\mu$ asphalt/mud lane, and 3-second runtime IMU fault injection), **13 C++ GoogleTest + 5 Python Pytest** automated unit tests, and GitHub Actions CI.

---

## System Architecture

```mermaid
flowchart TD
    subgraph SIM["Gazebo Harmonic (gz sim)"]
        GZ_CTRL["gz_ros2_control<br/>(Wheel Actuation & Encoders)"]
        GZ_IMU["Tactical MEMS IMU<br/>(100 Hz Gaussian Noise + Bias)"]
        GZ_GT["OdometryPublisher<br/>(Referee Ground Truth Only)"]
    end

    subgraph CPP["Core Layer (Modern C++17 / rclcpp)"]
        DIFF["izci_controller::DifferentialController<br/>(Eigen3 Inv. Kinematics + RK2 Odom + TF2)"]
        NOISY["izci_controller::NoisyOdometryNode<br/>(Incremental Slip + 6x6 Covariance)"]
        KF1D["izci_localization::KalmanYawFilter<br/>(1D Bayes/Kalman Filter)"]
        IMUREP["izci_localization::ImuRepublisher<br/>(Frame Standardizer + Fault Injection)"]
    end

    subgraph EKF_PKG["Sensor Fusion"]
        EKF["robot_localization::ekf_node<br/>(15-State EKF, 50 Hz)"]
    end

    subgraph PY["Autonomy & V&V Layer (Python 3 / rclpy)"]
        PP["izci_mission_eval::pure_pursuit_follower<br/>(Closed-Loop Waypoint Navigation)"]
        PATROL["izci_mission_eval::patrol_commander<br/>(V&V Open-Loop Maneuvers)"]
        MAST["izci_mission_eval::tf_mast_inspector<br/>(TF2 Listener + GetTransform Service)"]
        EVAL["izci_mission_eval::gnss_denied_evaluator<br/>(ATE / Yaw RMSE / RPE / NEES + Plots)"]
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

### Physical Specifications (`izci_ugv`)
| Parameter | Value | Notes |
|---|---|---|
| Chassis Dimensions & Mass | `0.500 × 0.340 × 0.140 m`, `8.0 kg` | Low-profile armored box, `0.040 m` ground clearance |
| Drive Wheels | $r = 0.080\text{ m}$, $L = 0.390\text{ m}$ | Velocity-controlled (`±25.0 rad/s` safety clamp) |
| TF2 Frame Tree | `odom → base_footprint → base_link → {wheels, casters, imu_link, sensor_mast_link → eo_camera_link}` | Plus parallel comparison branch `odom → base_footprint_noisy` |

---

## Closed-Loop Autonomous Mission (Noisy vs. EKF)

On the combined mission course (`mission_course.sdf`: Asphalt $\mu=0.90$ $\rightarrow$ Mud $\mu=0.22$ $\rightarrow$ Gravel Slope $\mu=0.40$ $\rightarrow$ 4 Waypoint Gates), the same **Pure Pursuit** closed-loop controller was executed using only wheel odometry vs. 15-state EKF feedback ([full report](docs/results/closed_loop/closed_loop_report.md)):

| Feedback Source | Gates Passed | Mean Cross-Track Error | Max CTE | Final Goal Error | Mission Status |
|---|---:|---:|---:|---:|:---:|
| **Noisy Wheel Odom** (`/izci/odom_noisy`) | `1 / 4` | `0.950 m` | `2.539 m` | `5.305 m` | **FAIL** |
| **15-State EKF** (`/odometry/filtered`) | **`4 / 4`** | **`0.131 m`** | **`0.440 m`** | **`0.310 m`** | **PASS** |

<p align="center">
  <img src="docs/results/closed_loop/closed_loop_comparison.png" alt="Closed-Loop Pure Pursuit Comparison" width="85%"/>
</p>

---

## Open-Loop Terrain Benchmarks (Asphalt vs. Loose Soil)

20-second `figure8` trajectory benchmark comparing wheel-only dead-reckoning against 15-state EKF fusion:

| Terrain Profile | Distance | Noisy RMSE / Drift% / CEP50 | **EKF RMSE / Drift% / CEP50** | **RMSE Improvement** |
|---|---:|---|---|---:|
| **Asphalt Proving Ground** ($\mu=1.0$) | `11.97 m` | `0.920 m` / `18.18%` / `0.480 m` | **`0.097 m` / `0.57%` / `0.040 m`** | **`+89.5%`** |
| **Loose Soil Terrain** ($\mu=0.35$) | `11.06 m` | `0.444 m` / `10.58%` / `0.189 m` | **`0.116 m` / `2.02%` / `0.098 m`** | **`+73.9%`** |

<p align="center">
  <img src="docs/results/trajectory_comparison.png" alt="Trajectory Comparison" width="49%"/>
  <img src="docs/results/error_over_time.png" alt="Error Over Time" width="49%"/>
</p>

---

## Automated V&V (Verification & Validation) Matrix

Executed via `python3 izci_mission_eval/scripts/run_vv_suite.py` across 4 isolated Gazebo worlds including an 18,432-triangle 3D rolling terrain STL mesh, a split-$\mu$ asphalt/mud lane, and a 3-second runtime IMU dropout ([full V&V report](docs/results/vv_suite/vv_report.md)):

| ID | Scenario | World | Fault Injection | ATE RMSE (Noisy → EKF) | Yaw RMSE (Noisy → EKF) | RPE (EKF) | Mean NEES | Verdict |
|---|---|---|---|---|---|---:|---:|:---:|
| **S1** | Straight & Brake | `asphalt` | None | `0.331 m` → **`0.099 m`** | `11.38°` → **`1.45°`** | `0.0070 m` | `0.01` | **PASS** |
| **S2** | In-Place 720° Spin | `soil` | None | `0.064 m` → **`0.060 m`** | `82.08°` → **`1.32°`** | `0.0084 m` | `0.00` | **PASS** |
| **S3** | Split-$\mu$ Asymmetric Slip | `split_mu` | None | `0.675 m` → `0.957 m` | `10.72°` → **`1.84°`** | `0.5543 m` | `1.24` | **FAIL (Limit)** |
| **S4** | 3D Rolling Mesh + Figure-8 | `rough` (STL) | **3s IMU Dropout** | `2.338 m` → **`1.639 m`** | `47.16°` → **`37.01°`** | `0.0904 m` | `0.04` | **FAIL (Limit)** |

<p align="center">
  <img src="docs/results/vv_suite/vv_dashboard.png" alt="V&V 4-Panel Dashboard" width="92%"/>
</p>

> **V&V Boundary Analysis:**
> - **S1 & S2 (PASS):** EKF reduces heading error by **98.4%** during slip-heavy 720° spins (`82.08° → 1.32°`) with consistent covariance (`NEES ≤ 2.0`).
> - **S3 (Split-$\mu$ Physical Limit):** EKF preserves heading (`1.84°`), while longitudinal mud slip inflates wheel `vx` — demonstrating why visual/LiDAR odometry is needed for longitudinal slip rejection.
> - **S4 (IMU Dropout Physical Limit):** During the 3s IMU blackout, EKF remains numerically stable (`NaN = false`) and outperforms raw odometry by 30%, but the accumulated heading offset is unobservable without an absolute heading reference (magnetometer / SLAM loop closure).

---

## Quick Start

### 1. Build Workspace
```bash
source /opt/ros/jazzy/setup.bash
cd ~/izci_ws
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source ~/izci_ws/install/setup.bash
```

### 2. Run Closed-Loop Autonomous Mission (with RViz2)
```bash
# EKF feedback (4/4 gates PASS)
ros2 launch izci_bringup izci_mission_course.launch.py odom_source:=ekf use_rviz:=true

# Noisy wheel odometry feedback (1/4 gates FAIL)
ros2 launch izci_bringup izci_mission_course.launch.py odom_source:=noisy use_rviz:=true
```

### 3. Run Open-Loop Terrain Simulations
```bash
# terrain: asphalt | soil | split_mu | rough   |   maneuver: figure8 | square | slalom | straight_brake | spin_720 | none
ros2 launch izci_bringup izci_gnss_denied_sim.launch.py terrain:=soil maneuver:=figure8 use_rviz:=true
```

### 4. Run Automated Unit Tests & V&V Suites
```bash
# C++17 GoogleTest suite (13 tests: kinematics, RK2 odometry, noisy slip, 1D Kalman)
colcon test --packages-select izci_controller izci_localization --event-handlers console_direct+

# Python Pytest suite (5 tests: TF2 mast service, V&V metrics, Pure Pursuit)
pytest -v src/izci_ugv/izci_mission_eval/test/test_tf_mast_inspector.py \
          src/izci_ugv/izci_mission_eval/test/test_gnss_denied_evaluator.py \
          src/izci_ugv/izci_mission_eval/test/test_pure_pursuit.py

# Full 4-scenario Gazebo V&V Suite (v1.0)
python3 src/izci_ugv/izci_mission_eval/scripts/run_vv_suite.py

# Single-command v2.0 Full V&V Suite (33 C++ GTest + 7 Python Pytest + Headless Gazebo SLAM & Barricade V&V)
python3 src/izci_ugv/izci_mission_eval/scripts/run_nav_vv_suite.py --scenario ALL --with-unit-tests

# Interactive GUI Autonomy (Gazebo + AMCL + Nav2 + RViz2)
ros2 launch izci_bringup izci_tactical_autonomy.launch.py

# Proving Ground Field Test Matrix (PG-1..PG-6 + PG-FULL)
python3 src/izci_ugv/izci_mission_eval/scripts/run_proving_ground.py --scenario ALL
# Watch a single scenario live in RViz2:
python3 src/izci_ugv/izci_mission_eval/scripts/run_proving_ground.py --scenario PG-5 --rviz
```

---

## v2.0 Autonomous SLAM & Nav2 V&V Results

| Scenario | Waypoints | Distance | SLAM / AMCL ATE RMSE | Pure Odom ATE RMSE | Min Clearance | Collisions | Result |
|---|---|---|---|---|---|---|---|
| **V2-S1:** Mud-Strip (`mu=0.22`) SLAM Loop Closure | `6/6` | `45.004 m` | **`0.1064 m`** | `0.9441 m` | `0.2416 m` | `0` | **PASS** |
| **V2-S3:** Dynamic Barricade Rerouting (`0.72 m` Door Blocked) | `1/1` | `9.758 m` | **`0.0537 m`** | `0.4197 m` | `0.3085 m` | `0` | **PASS** |

<p align="center">
  <img src="docs/results/nav_vv/vv_nav_dashboard.png" alt="IZCI v2.0 V&V Dashboard" width="650"/>
</p>

All measured metrics and per-scenario JSON/Markdown reports are automatically saved under [`docs/results/nav_vv/`](docs/results/nav_vv/).

---

## Proving Ground Field Test Matrix (`PG-1`–`PG-6` & `PG-FULL`)

Comprehensive field scenarios executed via `run_proving_ground.py` on [`worlds/proving_ground.sdf`](izci_description/worlds/proving_ground.sdf) ([full report](docs/results/proving_ground/proving_ground_report.md)):

| Scenario | Waypoints | Replans | Recoveries | Max Pitch | ATE (m) | Collisions | Result |
|---|---|---|---|---|---|---|---|
| **PG-1:** Narrow Gate + Dynamic Barricade | `1/1` | `4` | `0` | `0.0°` | `0.101` | `0` | **PASS** |
| **PG-2:** Dead-End Trap & Escape | `3/3` | `0` | `0` | `0.0°` | `0.099` | `0` | **PASS** |
| **PG-3:** Mud Strip (`mu=0.20`) + Slalom | `3/3` | `0` | `0` | `1.32°` | `0.085` | `0` | **PASS** |
| **PG-4:** 4.2° Ramp Climb, Plateau & Descent | `4/4` | `0` | `0` | `4.31°` | `0.482` | `0` | **PASS** |
| **PG-5:** Moving Vehicle Crossing | `2/2` | `0` | `0` | `0.0°` | `0.478` | `0` | **PASS** |
| **PG-6:** Safety Shield (`SafetyMonitor` Emergency Halt) | `0/1` *(halted safely)* | `0` | `5` | `0.0°` | `0.060` | `0` | **PASS** |
| **PG-FULL:** Integrated Full Course | `7/10` | `5` | `40` | `2.82°` | `3.876` | `0` | **FAIL** |

<p align="center">
  <img src="docs/results/proving_ground/proving_ground_dashboard_en.png" alt="IZCI Proving Ground Dashboard" width="750"/>
</p>

> **Engineering Note:** All 6 isolated field tests passed with `0` collisions. In `PG-FULL`, the robot completed waypoints `1–7` and entered recovery loops at waypoint `8/10` (ramp descent) with `0` collisions due to accumulated mud-strip SLAM drift (`ATE 3.876 m`), `inflation_radius: 0.55 m`, and 2D LiDAR downward pitch seeing the guardrail at `0.35 m`.
