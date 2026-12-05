#!/usr/bin/env python3
"""Kombine Sınav Parkurunda Kapalı Döngü Pure Pursuit Karşılaştırması (Noisy vs. EKF).

Aynı hedef rotayı önce odom_source:=noisy, sonra odom_source:=ekf ile koşturur;
Ground Truth üzerinden Cross-Track Error (CTE), Final Hedef Hatası ve
Geçilen Kapı Sayısı (4/4) metriklerini hesaplayıp grafik + rapor üretir.
"""
import json
import math
import os
import subprocess
import time

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from izci_mission_eval.pure_pursuit_follower import DEFAULT_WAYPOINTS, densify_waypoints


GATE_RADIUS_M = 0.65


def kill_all():
    for pat in [
        'gz sim', 'ruby.*gz', 'parameter_bridge', 'robot_state_publisher',
        'ekf_node', 'imu_republisher', 'kalman_yaw_filter',
        'noisy_odometry_node', 'differential_controller_node',
        'pure_pursuit_follower', 'gnss_denied_evaluator',
        'izci_mission_course.launch.py',
    ]:
        subprocess.run(['pkill', '-f', pat], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(1.5)


def compute_mission_metrics(gt_xy: np.ndarray, ref_pts: np.ndarray) -> dict:
    # Her GT noktası için referans rotaya en yakın mesafe (Cross-Track Error)
    ctes = []
    for p in gt_xy:
        ctes.append(float(np.min(np.linalg.norm(ref_pts - p, axis=1))))
    ctes = np.array(ctes, dtype=float)

    # 4 kapıdan (WP1..WP4) kaç tanesinden <= 0.65 m mesafeden geçti?
    gates = DEFAULT_WAYPOINTS[1:]
    gates_passed = 0
    for gx, gy in gates:
        min_d = float(np.min(np.linalg.norm(gt_xy - np.array([gx, gy]), axis=1)))
        if min_d <= GATE_RADIUS_M:
            gates_passed += 1

    goal = np.array(DEFAULT_WAYPOINTS[-1], dtype=float)
    final_goal_err = float(np.linalg.norm(gt_xy[-1] - goal))

    return {
        'mean_cte_m': float(np.mean(ctes)),
        'max_cte_m': float(np.max(ctes)),
        'final_goal_error_m': final_goal_err,
        'gates_passed': gates_passed,
        'total_gates': len(gates),
        'mission_success': (gates_passed == len(gates) and final_goal_err <= GATE_RADIUS_M),
    }


def run_trial(odom_source: str, base_out: str) -> dict:
    trial_dir = os.path.join(base_out, odom_source)
    os.makedirs(trial_dir, exist_ok=True)
    kill_all()

    print(f"\n>>> Running Closed-Loop Mission with odom_source:={odom_source} ...")
    cmd = [
        'ros2', 'launch', 'izci_bringup', 'izci_mission_course.launch.py',
        f'odom_source:={odom_source}',
        'use_rviz:=false',
    ]
    log_path = os.path.join(trial_dir, 'launch.log')
    with open(log_path, 'w', encoding='utf-8') as lf:
        proc = subprocess.Popen(cmd, stdout=lf, stderr=subprocess.STDOUT)

    try:
        # 17.5 m rota @ ~0.55 m/s ≈ 32s sim -> ~46s wall time bekle (veya hedefe ulaşınca erken bitir)
        deadline = time.monotonic() + 52.0
        while time.monotonic() < deadline:
            time.sleep(2.0)
            with open(log_path, 'r', encoding='utf-8', errors='ignore') as rf:
                if 'HEDEF KAPISINA ULASILDI' in rf.read():
                    time.sleep(2.0)
                    break

        srv_arg = f"{{save_plots: true, output_dir: '{trial_dir}'}}"
        subprocess.run(
            ['ros2', 'service', 'call', '/izci/get_drift_report',
             'izci_msgs/srv/GetDriftReport', srv_arg],
            check=True, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=15,
        )
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
        kill_all()

    with open(os.path.join(trial_dir, 'metrics.json'), 'r', encoding='utf-8') as f:
        eval_data = json.load(f)

    gt_xy = np.array(eval_data['gt_xy'], dtype=float)
    ref_pts = densify_waypoints(DEFAULT_WAYPOINTS, spacing=0.10)
    m = compute_mission_metrics(gt_xy, ref_pts)
    m['gt_xy'] = gt_xy.tolist()
    print(f"    [{odom_source.upper()}] Gates={m['gates_passed']}/{m['total_gates']} | "
          f"Mean CTE={m['mean_cte_m']:.3f}m | Max CTE={m['max_cte_m']:.3f}m | "
          f"Final Goal Err={m['final_goal_error_m']:.3f}m | "
          f"Mission={'PASS' if m['mission_success'] else 'FAIL'}")
    return m


def plot_comparison(noisy_m: dict, ekf_m: dict, out_png: str):
    ref = densify_waypoints(DEFAULT_WAYPOINTS, spacing=0.10)
    gt_noisy = np.array(noisy_m['gt_xy'])
    gt_ekf = np.array(ekf_m['gt_xy'])

    fig, ax = plt.subplots(figsize=(9, 7.5), dpi=150)
    ax.plot(ref[:, 0], ref[:, 1], 'k:', linewidth=2.0, label='Hedef Referans Rota (Waypoints)')

    # 4 Kapı çemberini çiz
    for i, (gx, gy) in enumerate(DEFAULT_WAYPOINTS[1:], start=1):
        color = '#1b8a3a' if i == 4 else '#e67700'
        label = 'Hedef Kapisi (GOAL, r=0.65m)' if i == 4 else (
            'Ara Kapilar (WP1-WP3)' if i == 1 else None
        )
        circle = plt.Circle((gx, gy), GATE_RADIUS_M, color=color, fill=False,
                            linestyle='--', linewidth=1.6, label=label)
        ax.add_patch(circle)
        ax.plot(gx, gy, 'o', color=color, markersize=6)
        ax.annotate(f'WP{i}' if i < 4 else 'GOAL', (gx + 0.15, gy + 0.15), fontsize=9, color=color)

    ax.plot(gt_noisy[:, 0], gt_noisy[:, 1], 'r--', linewidth=2.0,
            label=f"Noisy ile Surus (Gercek Iz — Kapilar: {noisy_m['gates_passed']}/4, Hedef Hata: {noisy_m['final_goal_error_m']:.2f}m)")
    ax.plot(gt_ekf[:, 0], gt_ekf[:, 1], 'b-', linewidth=2.4,
            label=f"EKF ile Surus (Gercek Iz — Kapilar: {ekf_m['gates_passed']}/4, Hedef Hata: {ekf_m['final_goal_error_m']:.2f}m)")

    ax.set_title('IZCI Kapali Dongu (Pure Pursuit) Gorev Karsilastirmasi: Noisy vs. EKF')
    ax.set_xlabel('X [m]')
    ax.set_ylabel('Y [m]')
    ax.axis('equal')
    ax.grid(True, linestyle=':', alpha=0.6)
    ax.legend(fontsize=8.5, loc='best')
    fig.tight_layout()
    fig.savefig(out_png)
    plt.close(fig)


def main():
    out_dir = os.path.expanduser('~/izci_ws/src/izci_ugv/docs/results/closed_loop')
    os.makedirs(out_dir, exist_ok=True)

    noisy_m = run_trial('noisy', out_dir)
    ekf_m = run_trial('ekf', out_dir)

    plot_comparison(noisy_m, ekf_m, os.path.join(out_dir, 'closed_loop_comparison.png'))

    report = [
        '# İZCİ Kapalı Döngü (Pure Pursuit) Görev Karşılaştırması',
        '',
        '| Karar Kaynağı | Geçilen Kapı | Ortalama CTE (Rotadan Sapma) | Max CTE | Hedef Kapı Hatası | Görev Sonucu |',
        '|---|---|---|---|---|---|',
        f"| **Noisy Odom (`/izci/odom_noisy`)** | {noisy_m['gates_passed']}/{noisy_m['total_gates']} | "
        f"{noisy_m['mean_cte_m']:.3f} m | {noisy_m['max_cte_m']:.3f} m | "
        f"{noisy_m['final_goal_error_m']:.3f} m | **{'PASS' if noisy_m['mission_success'] else 'FAIL'}** |",
        f"| **EKF Füzyonu (`/odometry/filtered`)** | **{ekf_m['gates_passed']}/{ekf_m['total_gates']}** | "
        f"**{ekf_m['mean_cte_m']:.3f} m** | **{ekf_m['max_cte_m']:.3f} m** | "
        f"**{ekf_m['final_goal_error_m']:.3f} m** | **{'PASS' if ekf_m['mission_success'] else 'FAIL'}** |",
        '',
        '![Kapalı Döngü Görev Karşılaştırması](closed_loop_comparison.png)',
    ]
    with open(os.path.join(out_dir, 'closed_loop_report.md'), 'w', encoding='utf-8') as f:
        f.write('\n'.join(report) + '\n')

    print(f"\nClosed-loop report saved to {os.path.join(out_dir, 'closed_loop_report.md')}")


if __name__ == '__main__':
    main()
