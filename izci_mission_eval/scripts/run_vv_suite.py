#!/usr/bin/env python3
"""İZCİ İKA Otomatik V&V (Verification & Validation) Test Harness.

4 resmi mühendislik senaryosunu Gazebo Harmonic'te izole olarak koşar,
şartname eşiklerine göre PASS/FAIL değerlendirir, vv_report.md,
vv_summary.json ve 4 panelli vv_dashboard.png üretir.
"""
import json
import os
import subprocess
import sys
import time

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np


SCENARIOS = [
    {
        'id': 'S1',
        'name': 'Straight & Brake (Asphalt)',
        'terrain': 'asphalt',
        'maneuver': 'straight_brake',
        'duration_sec': 12.0,
        'fault_dropout': None,
        'gates': {
            'max_ekf_rmse_m': 0.25,
            'max_ekf_yaw_deg': 4.0,
            'require_ekf_better_than_raw': False,
        },
    },
    {
        'id': 'S2',
        'name': 'In-Place 720 deg Spin (Loose Soil)',
        'terrain': 'soil',
        'maneuver': 'spin_720',
        'duration_sec': 16.0,
        'fault_dropout': None,
        'gates': {
            'max_ekf_rmse_m': 0.25,
            'max_ekf_yaw_deg': 6.0,
            'require_ekf_yaw_better_than_raw': True,
        },
    },
    {
        'id': 'S3',
        'name': 'Split-Mu Asymmetric Slip (Asphalt/Mud)',
        'terrain': 'split_mu',
        'maneuver': 'straight_brake',
        'duration_sec': 14.0,
        'fault_dropout': None,
        'gates': {
            'max_ekf_rmse_m': 0.30,
            'max_ekf_yaw_deg': 6.0,
            'require_ekf_better_than_raw': False,
        },
    },
    {
        'id': 'S4',
        'name': '3D Rolling Mesh + 3s IMU Dropout',
        'terrain': 'rough',
        'maneuver': 'figure8',
        'duration_sec': 24.0,
        'fault_dropout': (12.0, 3.0),  # (başlangıç sn, kesinti süresi sn)
        'gates': {
            'max_ekf_rmse_m': 0.50,
            'max_ekf_yaw_deg': 12.0,
            'require_ekf_better_than_raw': True,
        },
    },
]


def kill_sim_processes():
    patterns = [
        'gz sim', 'ruby.*gz', 'parameter_bridge', 'robot_state_publisher',
        'ekf_node', 'imu_republisher', 'kalman_yaw_filter',
        'noisy_odometry_node', 'differential_controller_node',
        'patrol_commander', 'gnss_denied_evaluator', 'tf_mast_inspector',
        'izci_gnss_denied_sim.launch.py',
    ]
    for pat in patterns:
        subprocess.run(['pkill', '-f', pat], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    time.sleep(1.5)


def evaluate_gates(metrics: dict, gates: dict):
    reasons = []
    if metrics.get('has_nan', True):
        reasons.append('NaN/Inf detected in EKF output')
    if metrics['ekf_rmse_m'] > gates['max_ekf_rmse_m']:
        reasons.append(f"EKF ATE RMSE {metrics['ekf_rmse_m']:.3f}m > {gates['max_ekf_rmse_m']}m")
    if metrics['ekf_yaw_rmse_deg'] > gates['max_ekf_yaw_deg']:
        reasons.append(
            f"EKF Yaw RMSE {metrics['ekf_yaw_rmse_deg']:.2f}deg > {gates['max_ekf_yaw_deg']}deg"
        )
    if gates.get('require_ekf_better_than_raw', False):
        if metrics['ekf_rmse_m'] >= metrics['raw_rmse_m']:
            reasons.append('EKF ATE RMSE not better than raw noisy odometry')
    if gates.get('require_ekf_yaw_better_than_raw', False):
        if metrics['ekf_yaw_rmse_deg'] >= metrics['raw_yaw_rmse_deg']:
            reasons.append('EKF Yaw RMSE not better than raw noisy odometry')
    return (len(reasons) == 0), reasons


def run_scenario(sc: dict, base_out_dir: str) -> dict:
    sc_dir = os.path.join(base_out_dir, sc['id'])
    os.makedirs(sc_dir, exist_ok=True)
    kill_sim_processes()

    print(f"\n>>> Running [{sc['id']}] {sc['name']} "
          f"(terrain={sc['terrain']}, maneuver={sc['maneuver']}, dur={sc['duration_sec']}s)")

    cmd = [
        'ros2', 'launch', 'izci_bringup', 'izci_gnss_denied_sim.launch.py',
        f"terrain:={sc['terrain']}",
        f"maneuver:={sc['maneuver']}",
        f"duration_sec:={sc['duration_sec']}",
        'use_rviz:=false',
    ]
    log_path = os.path.join(sc_dir, 'launch.log')
    with open(log_path, 'w', encoding='utf-8') as logf:
        proc = subprocess.Popen(cmd, stdout=logf, stderr=subprocess.STDOUT)

    try:
        # 7s başlama gecikmesi + manevra süresi * ~1.35 (RTF güvenlik payı)
        total_wait = 8.0 + sc['duration_sec'] * 1.35
        if sc['fault_dropout'] is not None:
            fault_start, fault_dur = sc['fault_dropout']
            wait_before = 7.0 + fault_start
            time.sleep(wait_before)
            print(f"    [FAULT INJECTION] Disabling /imu/ekf for {fault_dur:.1f}s...")
            subprocess.run(
                ['ros2', 'param', 'set', '/imu_republisher', 'dropout_active', 'true'],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            )
            time.sleep(fault_dur)
            print('    [FAULT INJECTION] Restoring /imu/ekf...')
            subprocess.run(
                ['ros2', 'param', 'set', '/imu_republisher', 'dropout_active', 'false'],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
            )
            remaining = max(2.0, total_wait - wait_before - fault_dur)
            time.sleep(remaining)
        else:
            time.sleep(total_wait)

        srv_arg = f"{{save_plots: true, output_dir: '{sc_dir}'}}"
        subprocess.run(
            ['ros2', 'service', 'call', '/izci/get_drift_report',
             'izci_msgs/srv/GetDriftReport', srv_arg],
            check=True,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
            timeout=15,
        )
    finally:
        proc.terminate()
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
        kill_sim_processes()

    with open(os.path.join(sc_dir, 'metrics.json'), 'r', encoding='utf-8') as f:
        metrics = json.load(f)

    passed, reasons = evaluate_gates(metrics, sc['gates'])
    status = 'PASS' if passed else 'FAIL'
    print(f"    [{status}] Dist={metrics['total_distance_m']:.2f}m | "
          f"ATE: {metrics['raw_rmse_m']:.3f}m -> {metrics['ekf_rmse_m']:.3f}m | "
          f"Yaw: {metrics['raw_yaw_rmse_deg']:.2f}deg -> {metrics['ekf_yaw_rmse_deg']:.2f}deg | "
          f"RPE: {metrics['ekf_rpe_m']:.4f}m | NEES: {metrics['ekf_mean_nees']:.2f}")
    if reasons:
        print(f"    Gate Failures: {', '.join(reasons)}")

    return {
        'id': sc['id'],
        'name': sc['name'],
        'terrain': sc['terrain'],
        'maneuver': sc['maneuver'],
        'fault_injection': '3s IMU Dropout' if sc['fault_dropout'] else 'None',
        'status': status,
        'reasons': reasons,
        'metrics': metrics,
    }


def generate_dashboard(results: list, out_png: str):
    fig, axes = plt.subplots(2, 2, figsize=(14, 11), dpi=150)
    axes = axes.ravel()

    for ax, res in zip(axes, results):
        m = res['metrics']
        gt = np.array(m['gt_xy'])
        noisy = np.array(m['noisy_xy'])
        ekf = np.array(m['ekf_xy'])

        ax.plot(gt[:, 0], gt[:, 1], 'g-', linewidth=2.2, label='Ground Truth')
        ax.plot(noisy[:, 0], noisy[:, 1], 'r--', linewidth=1.6,
                label=f"Noisy (ATE={m['raw_rmse_m']:.3f}m, Yaw={m['raw_yaw_rmse_deg']:.1f}°)")
        ax.plot(ekf[:, 0], ekf[:, 1], 'b-', linewidth=2.0,
                label=f"EKF (ATE={m['ekf_rmse_m']:.3f}m, Yaw={m['ekf_yaw_rmse_deg']:.1f}°)")

        badge_color = '#1b8a3a' if res['status'] == 'PASS' else '#c92a2a'
        ax.set_title(
            f"[{res['id']}] {res['name']} — {res['status']}",
            color=badge_color, fontweight='bold', fontsize=11,
        )
        ax.set_xlabel('X [m]')
        ax.set_ylabel('Y [m]')
        ax.axis('equal')
        ax.grid(True, linestyle=':', alpha=0.6)
        ax.legend(fontsize=8.5, loc='best')

    fig.suptitle(
        'IZCI UGV — Automated GNSS-Denied V&V Test Suite Dashboard',
        fontsize=14, fontweight='bold',
    )
    fig.tight_layout(rect=[0, 0.02, 1, 0.96])
    fig.savefig(out_png)
    plt.close(fig)


def write_markdown_report(results: list, out_md: str):
    lines = [
        '# İZCİ UGV — Automated V&V (Verification & Validation) Report',
        '',
        '| ID | Senaryo | Arazi | Arıza Enjeksiyonu | Mesafe | ATE RMSE (Noisy → EKF) | Yaw RMSE (Noisy → EKF) | RPE (EKF) | Mean NEES | Sonuç |',
        '|---|---|---|---|---|---|---|---|---|---|',
    ]
    for r in results:
        m = r['metrics']
        lines.append(
            f"| **{r['id']}** | {r['name']} | `{r['terrain']}` | {r['fault_injection']} | "
            f"{m['total_distance_m']:.2f} m | "
            f"{m['raw_rmse_m']:.3f} m → **{m['ekf_rmse_m']:.3f} m** | "
            f"{m['raw_yaw_rmse_deg']:.2f}° → **{m['ekf_yaw_rmse_deg']:.2f}°** | "
            f"{m['ekf_rpe_m']:.4f} m | {m['ekf_mean_nees']:.2f} | **{r['status']}** |"
        )
    lines.append('')
    lines.append('![V&V Dashboard](vv_dashboard.png)')
    with open(out_md, 'w', encoding='utf-8') as f:
        f.write('\n'.join(lines) + '\n')


def main():
    out_dir = sys.argv[1] if len(sys.argv) > 1 else os.path.expanduser(
        '~/izci_ws/src/izci_ugv/docs/results/vv_suite'
    )
    os.makedirs(out_dir, exist_ok=True)

    results = [run_scenario(sc, out_dir) for sc in SCENARIOS]

    # Özet JSON (yörünge dizileri olmadan kompakt)
    compact = []
    for r in results:
        m_clean = {k: v for k, v in r['metrics'].items() if k not in ('gt_xy', 'noisy_xy', 'ekf_xy')}
        compact.append({**r, 'metrics': m_clean})
    with open(os.path.join(out_dir, 'vv_summary.json'), 'w', encoding='utf-8') as f:
        json.dump(compact, f, indent=2)

    generate_dashboard(results, os.path.join(out_dir, 'vv_dashboard.png'))
    write_markdown_report(results, os.path.join(out_dir, 'vv_report.md'))

    all_passed = all(r['status'] == 'PASS' for r in results)
    print(f"\n=== V&V SUITE SUMMARY: {'ALL PASSED' if all_passed else 'SOME FAILED'} ===")
    print(f"Report saved to: {os.path.join(out_dir, 'vv_report.md')}")
    sys.exit(0 if all_passed else 1)


if __name__ == '__main__':
    main()
