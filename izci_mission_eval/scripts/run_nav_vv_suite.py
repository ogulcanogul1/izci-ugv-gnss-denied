#!/usr/bin/env python3
"""Gerçek Gazebo Harmonic + Nav2 headless V&V benchmark çalıştırıcısı (V2-S1 & V2-S3)."""

import argparse
import json
import os
import signal
import subprocess
import sys
import time

from izci_msgs.srv import GetNavReport
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node


BARRICADE_SDF = (
    "<sdf version='1.9'><model name='vv_barricade'><static>true</static>"
    "<link name='link'><collision name='c'><geometry><box><size>0.60 0.60 0.80</size></box>"
    "</geometry></collision><visual name='v'><geometry><box><size>0.60 0.60 0.80</size></box>"
    "</geometry><material><ambient>0.9 0.35 0.05 1</ambient></material></visual>"
    "</link></model></sdf>"
)

SCENARIOS = {
    'V2-S1': {
        'name': 'Mud-Strip SLAM Loop Closure (mu=0.22)',
        'launch_args': ['mode:=slam', 'planner:=izci_astar', 'controller:=izci_rpp'],
        # Batı kapısından çık -> güney çamur koridorunu (mu=0.22) geç -> tekrar batı kapısından HOME'a dön (Loop Closure!)
        'waypoints': [(-6.2, 0.0), (-6.2, -5.5), (4.5, -5.5), (-6.2, -5.5), (-6.2, 0.0), (0.0, 0.0)],
        'spawn_barricade_after_sec': None,
        'pass_fn': lambda m: m['collision_count'] == 0 and m['ate_rmse_m'] < 0.25 and m['ate_rmse_m'] <= 0.40 * max(0.01, m['odom_ate_rmse_m']),
    },
    'V2-S3': {
        'name': 'Dynamic Barricade Rerouting (0.72 m East Door Blocked)',
        'launch_args': ['mode:=localization', 'planner:=izci_astar', 'controller:=mppi'],
        # Doğu kapısından geçip WP_BRAVO'ya gitmek isterken 4 sn sonra kapı önüne barikat iner -> batı/kuzeyden dolaşır!
        'waypoints': [(6.2, 6.8)],
        'spawn_barricade_after_sec': 4.0,
        'barricade_xy': (2.4, 0.0),
        'pass_fn': lambda m: m['collision_count'] == 0 and m['min_obstacle_clearance_m'] >= 0.05,
    },
}


class VVMissionClient(Node):
    """Nav2 aksiyonlarını sırayla gönderip /izci/get_nav_report metriklerini toplar."""

    def __init__(self):
        super().__init__('vv_mission_client')
        self._nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self._bt_state_client = self.create_client(GetState, '/bt_navigator/get_state')
        self._report_client = self.create_client(GetNavReport, '/izci/get_nav_report')

    def wait_for_active_nav2(self, timeout_sec: float = 60.0) -> bool:
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            if self._nav_client.wait_for_server(timeout_sec=0.5) and \
                    self._bt_state_client.wait_for_service(timeout_sec=0.5):
                fut = self._bt_state_client.call_async(GetState.Request())
                while rclpy.ok() and not fut.done() and time.monotonic() < deadline:
                    rclpy.spin_once(self, timeout_sec=0.1)
                if fut.done() and fut.result() is not None:
                    if fut.result().current_state.id == State.PRIMARY_STATE_ACTIVE:
                        return True
            rclpy.spin_once(self, timeout_sec=0.2)
            time.sleep(0.3)
        return False

    def navigate_waypoints(
        self,
        waypoints: list,
        spawn_delay: float = None,
        barricade_xy: tuple = (2.4, 0.0),
        per_wp_timeout: float = 90.0,
    ) -> int:
        completed = 0
        barricade_spawned = False
        mission_t0 = time.monotonic()

        for idx, (wx, wy) in enumerate(waypoints):
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x = float(wx)
            goal.pose.pose.position.y = float(wy)
            goal.pose.pose.orientation.w = 1.0

            print(f'  [WP {idx + 1}/{len(waypoints)}] Hedef: ({wx:.2f}, {wy:.2f})', flush=True)
            send_fut = self._nav_client.send_goal_async(goal)
            while rclpy.ok() and not send_fut.done():
                rclpy.spin_once(self, timeout_sec=0.1)

            gh = send_fut.result()
            if gh is None or not gh.accepted:
                print(f'  [WP {idx + 1}] Reddedildi!', flush=True)
                continue

            res_fut = gh.get_result_async()
            wp_deadline = time.monotonic() + per_wp_timeout
            while rclpy.ok() and not res_fut.done() and time.monotonic() < wp_deadline:
                if spawn_delay is not None and not barricade_spawned:
                    if time.monotonic() - mission_t0 >= spawn_delay:
                        barricade_spawned = True
                        bx, by = barricade_xy
                        print(f'  [BARİKAT] ({bx:.2f}, {by:.2f}) noktasına indiriliyor!', flush=True)
                        subprocess.run(
                            [
                                'ros2', 'run', 'ros_gz_sim', 'create',
                                '-world', 'tactical_compound',
                                '-name', 'vv_barricade',
                                '-string', BARRICADE_SDF,
                                '-x', str(bx), '-y', str(by), '-z', '0.40',
                            ],
                            timeout=6.0,
                            check=False,
                        )
                rclpy.spin_once(self, timeout_sec=0.1)

            if res_fut.done() and res_fut.result() is not None:
                if res_fut.result().status == 4:
                    completed += 1
                    print(f'  [WP {idx + 1}] Tamamlandı.', flush=True)
                else:
                    print(f'  [WP {idx + 1}] Status={res_fut.result().status}', flush=True)
            else:
                print(f'  [WP {idx + 1}] Zaman aşımı!', flush=True)
                gh.cancel_goal_async()

        return completed

    def get_report(self, tag: str, out_dir: str) -> dict:
        if not self._report_client.wait_for_service(timeout_sec=5.0):
            return {}
        req = GetNavReport.Request()
        req.save_plots = True
        req.output_dir = out_dir
        req.scenario_tag = tag
        fut = self._report_client.call_async(req)
        deadline = time.monotonic() + 5.0
        while rclpy.ok() and not fut.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if fut.done() and fut.result() is not None:
            r = fut.result()
            return {
                'total_distance_m': round(r.total_distance_m, 3),
                'elapsed_time_sec': round(r.elapsed_time_sec, 2),
                'ate_rmse_m': round(r.ate_rmse_m, 4),
                'odom_ate_rmse_m': round(r.odom_ate_rmse_m, 4),
                'cross_track_rmse_m': round(r.cross_track_rmse_m, 4),
                'min_obstacle_clearance_m': round(r.min_obstacle_clearance_m, 4),
                'collision_count': int(r.collision_count),
                'summary': r.summary,
            }
        return {}


def _kill_proc_group(proc: subprocess.Popen):
    if proc.poll() is not None:
        return
    try:
        pgid = os.getpgid(proc.pid)
        os.killpg(pgid, signal.SIGINT)
        proc.wait(timeout=12)
        return
    except subprocess.TimeoutExpired:
        pass
    except Exception:
        return

    try:
        pgid = os.getpgid(proc.pid)
        os.killpg(pgid, signal.SIGTERM)
        proc.wait(timeout=5)
    except Exception:
        # GPU/WSLg bağlamlarını bozmamak için zorla SIGKILL göndermeden önce
        # yalnızca gerçekten takılı kalan süreçlere son çare olarak uygulanır.
        try:
            if proc.poll() is None:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except Exception:
            pass


def _cleanup_stale_processes():
    """Önceki oturumlardan kalmış olabilecek süreçleri GPU/WSLg'yi bozmadan nazikçe (SIGTERM) kapatır."""
    patterns = ['gz sim', 'component_container_isolated', 'rviz2', 'parameter_bridge']
    any_killed = False
    for pat in patterns:
        res = subprocess.run(['pkill', '-TERM', '-f', pat], check=False,
                             stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        if res.returncode == 0:
            any_killed = True
    if any_killed:
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline:
            still_alive = any(
                subprocess.run(['pgrep', '-f', pat], check=False,
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL).returncode == 0
                for pat in patterns
            )
            if not still_alive:
                break
            time.sleep(0.3)


def run_single_scenario(
    sid: str, cfg: dict, out_dir: str, gui: bool = False, rviz: bool = False
) -> dict:
    _cleanup_stale_processes()
    print(f'\n=== [{sid}] {cfg["name"]} ===', flush=True)
    open_rviz = gui or rviz
    cmd = [
        'ros2', 'launch', 'izci_bringup', 'izci_tactical_autonomy.launch.py',
        f'headless:={"false" if gui else "true"}',
        f'use_rviz:={"true" if open_rviz else "false"}',
    ] + cfg['launch_args']

    proc = subprocess.Popen(cmd, start_new_session=True)
    rclpy.init()
    client = VVMissionClient()
    result = {'id': sid, 'name': cfg['name'], 'passed': False}

    try:
        if not client.wait_for_active_nav2(timeout_sec=120.0 if (gui or rviz) else 60.0):
            result['error'] = 'Nav2 active timeout'
            return result

        completed = client.navigate_waypoints(
            cfg['waypoints'],
            spawn_delay=cfg.get('spawn_barricade_after_sec'),
            barricade_xy=cfg.get('barricade_xy', (2.4, 0.0)),
        )
        metrics = client.get_report(sid, os.path.join(out_dir, sid))
        metrics['waypoints_completed'] = completed
        metrics['waypoints_total'] = len(cfg['waypoints'])
        passed = bool(completed == len(cfg['waypoints']) and cfg['pass_fn'](metrics))
        result.update(metrics)
        result['passed'] = passed
        print(f'  [SONUÇ {sid}] PASS={passed} | {metrics.get("summary", "")}', flush=True)
        if gui or rviz:
            input('  [RViz2] Senaryo bitti. Pencereleri kapatıp devam etmek için Enter tuşuna bas...')
    finally:
        client.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        _kill_proc_group(proc)
        time.sleep(2.0)

    return result


def save_outputs(results: list, out_dir: str):
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, 'vv_nav_summary.json'), 'w', encoding='utf-8') as f:
        json.dump({'results': results}, f, indent=2)

    lines = [
        '# İZCİ v2.0 Otomatik V&V Raporu\n',
        '| Senaryo | Hedefler | ATE RMSE (m) | Odom ATE (m) | Min Mesafe (m) | Çarpışma | Sonuç |',
        '|---|---|---|---|---|---|---|',
    ]
    for r in results:
        wp_str = f"{r.get('waypoints_completed', 0)}/{r.get('waypoints_total', 0)}"
        status = 'PASS' if r.get('passed') else 'FAIL'
        lines.append(
            f"| **{r['id']}** ({r['name']}) | {wp_str} | "
            f"{r.get('ate_rmse_m', '-')} | {r.get('odom_ate_rmse_m', '-')} | "
            f"{r.get('min_obstacle_clearance_m', '-')} | {r.get('collision_count', '-')} | **{status}** |"
        )
    with open(os.path.join(out_dir, 'vv_nav_report.md'), 'w', encoding='utf-8') as f:
        f.write('\n'.join(lines) + '\n')

    # Basit kıyaslama grafiği
    ids = [r['id'] for r in results]
    ates = [r.get('ate_rmse_m', 0.0) for r in results]
    odom_ates = [r.get('odom_ate_rmse_m', 0.0) for r in results]

    fig, ax = plt.subplots(figsize=(7, 4))
    x = range(len(ids))
    ax.bar([i - 0.18 for i in x], odom_ates, width=0.35, label='Odom ATE RMSE (m)', color='#d9534f')
    ax.bar([i + 0.18 for i in x], ates, width=0.35, label='SLAM/AMCL ATE RMSE (m)', color='#2e86de')
    ax.set_xticks(list(x))
    ax.set_xticklabels(ids)
    ax.set_ylabel('RMSE (m)')
    ax.set_title('IZCI v2.0 GNSS-Denied Navigation V&V')
    ax.legend()
    ax.grid(axis='y', alpha=0.3)
    plt.tight_layout()
    plt.savefig(os.path.join(out_dir, 'vv_nav_dashboard.png'), dpi=150)
    plt.close(fig)


def run_unit_tests() -> bool:
    """C++ GoogleTest (33) ve Python Pytest (7) birim testlerini tek komutta koşturur."""
    print('\n=== [UNIT] C++ GoogleTest Suite ===', flush=True)
    r1 = subprocess.run(
        ['colcon', 'test', '--packages-select',
         'izci_controller', 'izci_localization', 'izci_mapping', 'izci_navigation'],
        check=False,
    )
    subprocess.run(['colcon', 'test-result', '--test-result-base', 'build'], check=False)

    print('\n=== [UNIT] Python Pytest Suite ===', flush=True)
    r2 = subprocess.run(
        [
            'pytest', '-v',
            'src/izci_ugv/izci_mission_eval/test/test_tf_mast_inspector.py',
            'src/izci_ugv/izci_mission_eval/test/test_gnss_denied_evaluator.py',
            'src/izci_ugv/izci_mission_eval/test/test_pure_pursuit.py',
            'src/izci_ugv/izci_mission_eval/test/test_patrol_action.py',
            'src/izci_ugv/izci_mission_eval/test/test_nav_mission_evaluator.py',
        ],
        check=False,
    )
    return r1.returncode == 0 and r2.returncode == 0


def main():
    parser = argparse.ArgumentParser(description='IZCI v2.0 Purpose-Driven V&V Suite')
    parser.add_argument('--scenario', choices=list(SCENARIOS.keys()) + ['ALL'], default='ALL')
    parser.add_argument('--with-unit-tests', action='store_true', help='C++ GTest ve Pytestleri de çalıştır')
    parser.add_argument('--rviz', action='store_true', help='Gazebo headless + sadece RViz2 ile akıcı canlı izle')
    parser.add_argument('--gui', action='store_true', help='Gazebo GUI ve RViz2 pencerelerini birlikte aç')
    parser.add_argument('--out-dir', default='src/izci_ugv/docs/results/nav_vv')
    args = parser.parse_args()

    unit_ok = True
    if args.with_unit_tests:
        unit_ok = run_unit_tests()

    selected = list(SCENARIOS.keys()) if args.scenario == 'ALL' else [args.scenario]
    results = [
        run_single_scenario(sid, SCENARIOS[sid], args.out_dir, gui=args.gui, rviz=args.rviz)
        for sid in selected
    ]
    save_outputs(results, args.out_dir)

    all_passed = unit_ok and all(r.get('passed') for r in results)
    sys.exit(0 if all_passed else 1)


if __name__ == '__main__':
    main()
