#!/usr/bin/env python3
"""İZCİ v2.0 Gerçek Test Matrisi ve Entegre Proving Ground Koşucusu.

Tek bir engel yerine robotu şu gerçek saha zorluklarında sınar:
  - PG-1: Dar kapı + dinamik barikat (rota değiştirme kararı)
  - PG-2: Çıkmaz sokak (dead-end tuzak + geri dönüş/kurtarma kararı)
  - PG-3: Çamurlu zemin (mu=0.20) + slalom direkleri (kayma altında SLAM)
  - PG-4: 7.4° rampa tırmanma, plato geçişi ve iniş (eğim + 3B kararlılık)
  - PG-FULL: Hepsini tek görevde birleştiren tam parkur turu

Her adımda robotun neden karar değiştirdiğini (replan / recovery / eğim / kayma)
canlı olarak terminale yazar ve rapor üretir.
"""

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import time

from ament_index_python.packages import get_package_share_directory
from izci_msgs.srv import GetNavReport
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from nav_msgs.msg import Odometry, Path
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String


BARRICADE_SDF = (
    "<sdf version='1.9'><model name='pg_barricade'><static>true</static>"
    "<link name='link'><collision name='c'><geometry><box><size>0.60 0.90 0.80</size></box>"
    "</geometry></collision><visual name='v'><geometry><box><size>0.60 0.90 0.80</size></box>"
    "</geometry><material><ambient>0.9 0.35 0.05 1</ambient></material></visual>"
    "</link></model></sdf>"
)

EMERGENCY_BOX_SDF = (
    "<sdf version='1.9'><model name='pg_emergency_box'><static>true</static>"
    "<link name='link'><collision name='c'><geometry><box><size>0.45 0.45 0.80</size></box>"
    "</geometry></collision><visual name='v'><geometry><box><size>0.45 0.45 0.80</size></box>"
    "</geometry><material><ambient>0.95 0.15 0.15 1</ambient></material></visual>"
    "</link></model></sdf>"
)

MOVING_CART_SDF = (
    "<sdf version='1.9'><model name='moving_patrol_cart'><static>false</static>"
    "<link name='link'>"
    "<inertial><mass>20.0</mass><inertia><ixx>1.0</ixx><iyy>1.0</iyy><izz>1.0</izz></inertia></inertial>"
    "<collision name='c'><geometry><box><size>0.55 0.45 0.75</size></box></geometry></collision>"
    "<visual name='v'><geometry><box><size>0.55 0.45 0.75</size></box></geometry>"
    "<material><ambient>0.95 0.80 0.05 1</ambient><diffuse>0.98 0.85 0.10 1</diffuse></material></visual>"
    "</link>"
    "<plugin filename='gz-sim-trajectory-follower-system' name='gz::sim::systems::TrajectoryFollower'>"
    "<link_name>link</link_name><loop>true</loop><force>200</force><torque>50</torque>"
    "<waypoints>"
    "<waypoint>1.6 2.5</waypoint>"
    "<waypoint>1.6 -2.5</waypoint>"
    "</waypoints>"
    "</plugin>"
    "</model></sdf>"
)


def _quat_to_rp_deg(qx: float, qy: float, qz: float, qw: float):
    sinr_cosp = 2.0 * (qw * qx + qy * qz)
    cosr_cosp = 1.0 - 2.0 * (qx * qx + qy * qy)
    roll = math.degrees(math.atan2(sinr_cosp, cosr_cosp))

    sinp = 2.0 * (qw * qy - qz * qx)
    sinp = max(-1.0, min(1.0, sinp))
    pitch = math.degrees(math.asin(sinp))
    return roll, pitch


SCENARIOS = {
    'PG-1': {
        'name': 'Dar Kapı + Dinamik Barikat (Yeniden Rotalama)',
        'launch_args': ['mode:=slam', 'planner:=izci_astar', 'controller:=mppi'],
        'waypoints': [(5.5, 0.0)],
        'spawn_barricade_after_sec': 2.5,
        'barricade_xy': (3.2, 0.0),
        'per_wp_timeout': 110.0,
        'pass_fn': lambda m: m['collision_count'] == 0 and m['replan_count'] >= 1,
    },
    'PG-2': {
        'name': 'Çıkmaz Sokak Tuzağı (Karar Verme & Geri Çıkış)',
        'launch_args': ['mode:=slam', 'planner:=izci_astar', 'controller:=mppi'],
        'waypoints': [(4.5, 2.5), (7.5, 4.8), (1.5, 6.5)],
        'spawn_barricade_after_sec': None,
        'per_wp_timeout': 110.0,
        'pass_fn': lambda m: m['collision_count'] == 0 and m['min_obstacle_clearance_m'] >= 0.05,
    },
    'PG-3': {
        'name': 'Çamur Şeridi (mu=0.20) + Slalom Kayma Testi',
        'launch_args': ['mode:=slam', 'planner:=izci_astar', 'controller:=izci_rpp'],
        'waypoints': [(-1.5, 6.5), (-4.5, 6.2), (-8.0, 6.5)],
        'spawn_barricade_after_sec': None,
        'per_wp_timeout': 100.0,
        'pass_fn': lambda m: m['collision_count'] == 0 and m['ate_rmse_m'] < 0.35,
    },
    'PG-4': {
        'name': '4.2° Rampa Tırmanma, Plato ve İniş Testi',
        'launch_args': ['mode:=slam', 'planner:=izci_astar', 'controller:=mppi'],
        'waypoints': [(-4.5, 4.2), (-8.0, 4.2), (-8.0, -0.5), (-8.0, -5.0)],
        'spawn_barricade_after_sec': None,
        'per_wp_timeout': 110.0,
        'pass_fn': lambda m: m['collision_count'] == 0 and m['max_pitch_deg'] >= 3.5,
    },
    'PG-5': {
        'name': 'Hareketli Araç Çapraz Geçişi (Dinamik Yol Verme)',
        'launch_args': ['mode:=slam', 'planner:=izci_astar', 'controller:=mppi'],
        'waypoints': [(2.8, 0.0), (0.0, 0.0)],
        'spawn_moving_cart': True,
        'per_wp_timeout': 90.0,
        'pass_fn': lambda m: m['collision_count'] == 0 and m['min_obstacle_clearance_m'] >= 0.05,
    },
    'PG-6': {
        'name': 'Güvenlik Kalkanı & Ani Yakın Engel Acil Freni',
        'launch_args': ['mode:=slam', 'planner:=izci_astar', 'controller:=mppi'],
        'waypoints': [(2.80, 0.0)],
        'spawn_emergency_ahead_x': 0.01,
        'allow_safety_halt': True,
        'per_wp_timeout': 45.0,
        'pass_fn': lambda m: m['collision_count'] == 0 and m['safety_triggered'],
    },
    'PG-FULL': {
        'name': 'Entegre Proving Ground (Barikat + Çıkmaz + Çamur + Rampa + Dönüş)',
        'launch_args': ['mode:=slam', 'planner:=izci_astar', 'controller:=mppi'],
        'waypoints': [
            (5.5, 0.0),     # 1. Dar kapı / dinamik barikatı aş
            (4.5, 2.5),     # 2. Çıkmaz sokak ağzına yaklaş
            (7.5, 4.8),     # 3. Çıkmaz sokağa gir
            (1.5, 6.5),     # 4. Çıkmazdan kurtulup kuzeye çık
            (-4.5, 6.2),    # 5. Çamur + slalom şeridini geç
            (-8.0, 4.2),    # 6. Rampa girişine hizalan
            (-8.0, -0.5),   # 7. Rampa platosuna çık
            (-8.0, -5.0),   # 8. Rampadan in
            (-1.5, -6.5),   # 9. Güney engellerini aş
            (0.0, 0.0),     # 10. Başlangıç noktasına dön (Loop Closure)
        ],
        'spawn_barricade_after_sec': 2.5,
        'barricade_xy': (3.2, 0.0),
        'per_wp_timeout': 120.0,
        'pass_fn': lambda m: (
            m['collision_count'] == 0
            and m['max_pitch_deg'] >= 3.5
            and m['replan_count'] >= 1
        ),
    },
}


class ProvingGroundClient(Node):
    """Nav2 aksiyonlarını yönetir ve robotun karar/fizik telemetrisini izler."""

    def __init__(self):
        super().__init__('proving_ground_client')
        self._nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self._bt_state_client = self.create_client(GetState, '/bt_navigator/get_state')
        self._report_client = self.create_client(GetNavReport, '/izci/get_nav_report')

        self.replan_count = 0
        self.recovery_count = 0
        self.safety_triggered = False
        self.max_z_m = 0.0
        self.max_pitch_deg = 0.0
        self.max_roll_deg = 0.0
        self._gt_xy = (0.0, 0.0)
        self._last_plan_sig = None
        self._last_replan_log_t = 0.0

        self.create_subscription(Path, '/plan', self._plan_cb, 10)
        self.create_subscription(Odometry, '/izci/ground_truth/odom', self._gt_cb, 20)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, 10)
        self.create_subscription(String, '/izci/safety_state', self._safety_state_cb, 10)
        self.create_subscription(Bool, '/izci/safety_stop', self._safety_stop_cb, 10)
        self._min_front_dist = float('inf')

    def _plan_cb(self, msg: Path):
        if len(msg.poses) < 2:
            return
        mid = msg.poses[len(msg.poses) // 2].pose.position
        end = msg.poses[-1].pose.position
        goal_sig = (round(end.x, 1), round(end.y, 1))
        mid_xy = (mid.x, mid.y)
        if self._last_plan_sig is not None:
            prev_goal, prev_mid, prev_n = self._last_plan_sig
            if goal_sig == prev_goal:
                mid_shift = math.hypot(mid_xy[0] - prev_mid[0], mid_xy[1] - prev_mid[1])
                # Aynı hedefe giderken orta nokta >1.0 m kaydıysa veya rota >15 nokta uzadıysa gerçek rota değişimi vardır
                if mid_shift > 1.0 or (len(msg.poses) - prev_n) > 15:
                    self.replan_count += 1
                    now = time.monotonic()
                    if now - self._last_replan_log_t > 2.0:
                        self._last_replan_log_t = now
                        print(
                            f'  [KARAR #{self.replan_count}] Engel/maliyet nedeniyle rota değiştirildi -> '
                            f'yeni orta nokta ({mid.x:.1f}, {mid.y:.1f}), hedef ({end.x:.1f}, {end.y:.1f})',
                            flush=True,
                        )
        self._last_plan_sig = (goal_sig, mid_xy, len(msg.poses))

    def _gt_cb(self, msg: Odometry):
        self._gt_xy = (float(msg.pose.pose.position.x), float(msg.pose.pose.position.y))
        z = float(msg.pose.pose.position.z)
        q = msg.pose.pose.orientation
        roll, pitch = _quat_to_rp_deg(q.x, q.y, q.z, q.w)
        if z > self.max_z_m:
            self.max_z_m = z
        if abs(pitch) > self.max_pitch_deg:
            self.max_pitch_deg = abs(pitch)
        if abs(roll) > self.max_roll_deg:
            self.max_roll_deg = abs(roll)

    def _scan_cb(self, msg: LaserScan):
        valid = [r for r in msg.ranges if msg.range_min < r < msg.range_max]
        if valid:
            self._min_front_dist = min(valid)

    def _safety_state_cb(self, msg: String):
        if msg.data in ('WARNING', 'DANGER') and not self.safety_triggered:
            self.safety_triggered = True
            print(f'  [GÜVENLİK] SafetyMonitor durumu: {msg.data}!', flush=True)

    def _safety_stop_cb(self, msg: Bool):
        if msg.data and not self.safety_triggered:
            self.safety_triggered = True
            print('  [GÜVENLİK] Acil durdurma (/izci/safety_stop=True) tetiklendi!', flush=True)

    def wait_for_active_nav2(self, timeout_sec: float = 90.0) -> bool:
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
        spawn_moving_cart: bool = False,
        spawn_emergency_ahead_x: float = None,
        per_wp_timeout: float = 110.0,
    ) -> int:
        completed = 0
        barricade_spawned = False
        emergency_spawned = False
        mission_t0 = time.monotonic()
        last_seen_recoveries = 0

        if spawn_moving_cart:
            print('  [OLAY] Hareketli devriye aracı (1.6, -2.5 <-> +2.5) sahneye çıkarılıyor!', flush=True)
            subprocess.run(
                [
                    'ros2', 'run', 'ros_gz_sim', 'create',
                    '-world', 'proving_ground',
                    '-name', 'moving_patrol_cart',
                    '-string', MOVING_CART_SDF,
                    '-x', '1.6', '-y', '-2.5', '-z', '0.40',
                ],
                check=False,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )

        def _fb_cb(fb_msg):
            nonlocal last_seen_recoveries
            rec = int(fb_msg.feedback.number_of_recoveries)
            if rec > last_seen_recoveries:
                delta = rec - last_seen_recoveries
                self.recovery_count += delta
                last_seen_recoveries = rec
                print(
                    f'  [KURTARMA #{self.recovery_count}] Robot sıkışma/engel algıladı -> '
                    f'geri çekilme veya dönüş manevrası başlattı (en yakın engel: {self._min_front_dist:.2f} m)',
                    flush=True,
                )

        prev_x, prev_y = 0.0, 0.0
        for idx, (wx, wy) in enumerate(waypoints):
            yaw = math.atan2(float(wy) - prev_y, float(wx) - prev_x)
            prev_x, prev_y = float(wx), float(wy)
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x = float(wx)
            goal.pose.pose.position.y = float(wy)
            goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
            goal.pose.pose.orientation.w = math.cos(yaw / 2.0)

            print(f'  [HEDEF {idx + 1}/{len(waypoints)}] ({wx:.2f}, {wy:.2f}) noktasına gidiliyor...', flush=True)
            send_fut = self._nav_client.send_goal_async(goal, feedback_callback=_fb_cb)
            while rclpy.ok() and not send_fut.done():
                rclpy.spin_once(self, timeout_sec=0.1)

            gh = send_fut.result()
            if gh is None or not gh.accepted:
                print(f'  [HEDEF {idx + 1}] Nav2 tarafından reddedildi!', flush=True)
                continue

            last_seen_recoveries = 0
            res_fut = gh.get_result_async()
            wp_deadline = time.monotonic() + per_wp_timeout
            while rclpy.ok() and not res_fut.done() and time.monotonic() < wp_deadline:
                if spawn_delay is not None and not barricade_spawned:
                    if time.monotonic() - mission_t0 >= spawn_delay:
                        barricade_spawned = True
                        bx, by = barricade_xy
                        print(f'  [OLAY] ({bx:.2f}, {by:.2f}) noktasına dinamik barikat indirildi!', flush=True)
                        subprocess.run(
                            [
                                'ros2', 'run', 'ros_gz_sim', 'create',
                                '-world', 'proving_ground',
                                '-name', 'pg_barricade',
                                '-string', BARRICADE_SDF,
                                '-x', str(bx), '-y', str(by), '-z', '0.40',
                            ],
                            check=False,
                            stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL,
                        )
                if spawn_emergency_ahead_x is not None and not emergency_spawned:
                    if self._gt_xy[0] >= spawn_emergency_ahead_x:
                        emergency_spawned = True
                        ex = 1.35
                        ey = self._gt_xy[1]
                        print(f'  [OLAY] Robotun önüne ({ex:.2f}, {ey:.2f}) ani engel bırakıldı!', flush=True)
                        subprocess.run(
                            [
                                'ros2', 'run', 'ros_gz_sim', 'create',
                                '-world', 'proving_ground',
                                '-name', 'pg_emergency_box',
                                '-string', EMERGENCY_BOX_SDF,
                                '-x', f'{ex:.2f}', '-y', f'{ey:.2f}', '-z', '0.40',
                            ],
                            check=False,
                            stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL,
                        )
                rclpy.spin_once(self, timeout_sec=0.1)

            if res_fut.done():
                status = res_fut.result().status
                if status == 4:  # SUCCEEDED
                    completed += 1
                    print(
                        f'  [HEDEF {idx + 1}] Ulaşıldı! '
                        f'(max_z={self.max_z_m:.2f} m, max_pitch={self.max_pitch_deg:.1f}°)',
                        flush=True,
                    )
                else:
                    print(f'  [HEDEF {idx + 1}] Tamamlanamadı (status={status}).', flush=True)
            else:
                print(f'  [HEDEF {idx + 1}] Zaman aşımı ({per_wp_timeout}s)!', flush=True)
                gh.cancel_goal_async()
                time.sleep(0.5)

        return completed

    def get_report(self, scenario_id: str, out_dir: str) -> dict:
        os.makedirs(out_dir, exist_ok=True)
        if not self._report_client.wait_for_service(timeout_sec=5.0):
            return {'summary': 'GetNavReport servisi bulunamadı'}
        req = GetNavReport.Request()
        req.save_plots = True
        req.output_dir = out_dir
        req.scenario_tag = scenario_id
        fut = self._report_client.call_async(req)
        while rclpy.ok() and not fut.done():
            rclpy.spin_once(self, timeout_sec=0.1)
        res = fut.result()
        return {
            'total_distance_m': round(res.total_distance_m, 3),
            'ate_rmse_m': round(res.ate_rmse_m, 3),
            'odom_ate_rmse_m': round(res.odom_ate_rmse_m, 3),
            'cross_track_rmse_m': round(res.cross_track_rmse_m, 3),
            'min_obstacle_clearance_m': round(res.min_obstacle_clearance_m, 3),
            'collision_count': int(res.collision_count),
            'summary': res.summary,
        }


def _graceful_stop_proc_group(proc: subprocess.Popen):
    """Süreç grubunu GPU/WSLg güvenliği için SIGINT -> SIGTERM ile nazikçe kapatır."""
    if proc.poll() is not None:
        return
    for sig, wait_s in [(signal.SIGINT, 12), (signal.SIGTERM, 6)]:
        try:
            pgid = os.getpgid(proc.pid)
            os.killpg(pgid, sig)
            proc.wait(timeout=wait_s)
            return
        except subprocess.TimeoutExpired:
            continue
        except Exception:
            return


def _cleanup_stale_processes():
    """Önceki oturumlardan kalan süreçleri yalnızca SIGTERM ile temizler (asla SIGKILL/-9 değil)."""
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
    sid: str, cfg: dict, world_path: str, out_dir: str, gui: bool = False, rviz: bool = False
) -> dict:
    _cleanup_stale_processes()
    print(f'\n=== [{sid}] {cfg["name"]} ===', flush=True)
    open_rviz = gui or rviz
    cmd = [
        'ros2', 'launch', 'izci_bringup', 'izci_tactical_autonomy.launch.py',
        f'world:={world_path}',
        f'headless:={"false" if gui else "true"}',
        f'use_rviz:={"true" if open_rviz else "false"}',
    ] + cfg['launch_args']

    proc = subprocess.Popen(cmd, start_new_session=True)
    rclpy.init()
    client = ProvingGroundClient()
    result = {'id': sid, 'name': cfg['name'], 'passed': False}

    try:
        if not client.wait_for_active_nav2(timeout_sec=120.0 if open_rviz else 95.0):
            result['error'] = 'Nav2 active timeout'
            return result

        completed = client.navigate_waypoints(
            cfg['waypoints'],
            spawn_delay=cfg.get('spawn_barricade_after_sec'),
            barricade_xy=cfg.get('barricade_xy', (2.4, 0.0)),
            spawn_moving_cart=cfg.get('spawn_moving_cart', False),
            spawn_emergency_ahead_x=cfg.get('spawn_emergency_ahead_x'),
            per_wp_timeout=cfg.get('per_wp_timeout', 110.0),
        )
        metrics = client.get_report(sid, os.path.join(out_dir, sid))
        metrics['waypoints_completed'] = completed
        metrics['waypoints_total'] = len(cfg['waypoints'])
        metrics['replan_count'] = client.replan_count
        metrics['recovery_count'] = client.recovery_count
        metrics['safety_triggered'] = client.safety_triggered
        metrics['max_z_m'] = round(client.max_z_m, 3)
        metrics['max_pitch_deg'] = round(client.max_pitch_deg, 2)
        metrics['max_roll_deg'] = round(client.max_roll_deg, 2)

        wp_ok = (completed == len(cfg['waypoints'])) or bool(cfg.get('allow_safety_halt', False))
        passed = bool(wp_ok and cfg['pass_fn'](metrics))
        result.update(metrics)
        result['passed'] = passed
        print(
            f'  [SONUÇ {sid}] PASS={passed} | Hedef: {completed}/{len(cfg["waypoints"])} | '
            f'Karar(Replan): {client.replan_count} | Kurtarma: {client.recovery_count} | '
            f'MaxYükseklik: {client.max_z_m:.2f}m | MaxEğim: {client.max_pitch_deg:.1f}° | '
            f'Çarpışma: {metrics.get("collision_count", "-")}',
            flush=True,
        )
        if open_rviz:
            input('  [RViz2] Senaryo bitti. Pencereleri kapatıp devam etmek için Enter tuşuna bas...')
    finally:
        client.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        _graceful_stop_proc_group(proc)
        time.sleep(2.0)

    return result


def save_outputs(results: list, out_dir: str):
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, 'proving_ground_summary.json'), 'w', encoding='utf-8') as f:
        json.dump({'results': results}, f, indent=2, ensure_ascii=False)

    lines = [
        '# İZCİ v2.0 Proving Ground Test Matrisi Raporu\n',
        '| Senaryo | Hedefler | Replan | Kurtarma | Max Z (m) | Max Eğim (°) | ATE (m) | Çarpışma | Sonuç |',
        '|---|---|---|---|---|---|---|---|---|',
    ]
    for r in results:
        wp_str = f"{r.get('waypoints_completed', 0)}/{r.get('waypoints_total', 0)}"
        status = 'PASS' if r.get('passed') else 'FAIL'
        lines.append(
            f"| **{r['id']}** ({r['name']}) | {wp_str} | "
            f"{r.get('replan_count', 0)} | {r.get('recovery_count', 0)} | "
            f"{r.get('max_z_m', 0.0)} | {r.get('max_pitch_deg', 0.0)} | "
            f"{r.get('ate_rmse_m', '-')} | {r.get('collision_count', '-')} | **{status}** |"
        )
    with open(os.path.join(out_dir, 'proving_ground_report.md'), 'w', encoding='utf-8') as f:
        f.write('\n'.join(lines) + '\n')

    # Sunum için 2 panelli özet grafik üret (TR ve EN)
    if results:
        ids = [r['id'] for r in results]
        ates = [float(r.get('ate_rmse_m', 0.0) or 0.0) for r in results]
        odom_ates = [float(r.get('odom_ate_rmse_m', 0.0) or 0.0) for r in results]
        replans = [int(r.get('replan_count', 0) or 0) for r in results]
        pitches = [float(r.get('max_pitch_deg', 0.0) or 0.0) for r in results]

        chart_specs = [
            (
                'proving_ground_dashboard.png',
                'Yerelleştirme Hatası (Odom vs SLAM)',
                'Karar Verme & Arazi Performansı',
                'Rota Değişimi (Replan)',
                'Max Eğim (°)',
            ),
            (
                'proving_ground_dashboard_en.png',
                'Localization Error (Odom vs SLAM)',
                'Decision-Making & Terrain Performance',
                'Replans',
                'Max Pitch (°)',
            ),
        ]

        for fname, t1, t2, lbl_rep, lbl_pitch in chart_specs:
            fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11, 4.2))
            x = range(len(ids))
            ax1.bar([i - 0.18 for i in x], odom_ates, width=0.35, label='Odom ATE (m)', color='#e67e22')
            ax1.bar([i + 0.18 for i in x], ates, width=0.35, label='SLAM ATE (m)', color='#2980b9')
            ax1.set_xticks(list(x))
            ax1.set_xticklabels(ids)
            ax1.set_ylabel('RMSE (m)')
            ax1.set_title(t1)
            ax1.legend()
            ax1.grid(axis='y', alpha=0.3)

            ax2.bar([i - 0.18 for i in x], replans, width=0.35, label=lbl_rep, color='#8e44ad')
            ax2.bar([i + 0.18 for i in x], pitches, width=0.35, label=lbl_pitch, color='#16a085')
            ax2.set_xticks(list(x))
            ax2.set_xticklabels([f"{i}\n({'PASS' if r.get('passed') else 'FAIL'})" for i, r in zip(ids, results)])
            for tick, r in zip(ax2.get_xticklabels(), results):
                tick.set_color('#27ae60' if r.get('passed') else '#c0392b')
                tick.set_fontweight('bold')
            ax2.set_title(t2)
            ax2.legend()
            ax2.grid(axis='y', alpha=0.3)

            plt.tight_layout()
            plt.savefig(os.path.join(out_dir, fname), dpi=150)
            plt.close(fig)


def main():
    desc_share = get_package_share_directory('izci_description')
    default_world = os.path.join(desc_share, 'worlds', 'proving_ground.sdf')

    parser = argparse.ArgumentParser(description='IZCI v2.0 Proving Ground Test Matrisi')
    parser.add_argument('--scenario', choices=list(SCENARIOS.keys()) + ['ALL'], default='PG-FULL')
    parser.add_argument('--world', default=default_world)
    parser.add_argument('--rviz', action='store_true', help='Gazebo headless + RViz2 ile canlı izle')
    parser.add_argument('--gui', action='store_true', help='Gazebo GUI + RViz2 birlikte aç')
    parser.add_argument('--out-dir', default='src/izci_ugv/docs/results/proving_ground')
    args = parser.parse_args()

    selected = list(SCENARIOS.keys()) if args.scenario == 'ALL' else [args.scenario]
    results = [
        run_single_scenario(sid, SCENARIOS[sid], args.world, args.out_dir, gui=args.gui, rviz=args.rviz)
        for sid in selected
    ]
    save_outputs(results, args.out_dir)

    all_passed = all(r.get('passed') for r in results)
    sys.exit(0 if all_passed else 1)


if __name__ == '__main__':
    main()
