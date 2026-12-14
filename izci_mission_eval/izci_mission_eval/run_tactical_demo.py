#!/usr/bin/env python3
"""Tek komutla İZCİ v2.0 simülasyon + Nav2 + otomatik hedef + V&V raporu çalıştırıcısı."""

import argparse
import os
import shutil
import signal
import subprocess
import sys
import time

from izci_msgs.srv import GetNavReport
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node


class TacticalDemoRunner(Node):
    """Nav2 aksiyon sunucusunu bekler, hedefi gönderir ve V&V raporunu alır."""

    def __init__(self):
        super().__init__('tactical_demo_runner')
        self._nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self._bt_state_client = self.create_client(GetState, '/bt_navigator/get_state')
        self._report_client = self.create_client(GetNavReport, '/izci/get_nav_report')
        self._last_fb_print = 0.0

    def wait_for_nav2(self, timeout_sec: float = 60.0) -> bool:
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

    def send_goal_and_wait(self, x: float, y: float, timeout_sec: float = 120.0) -> bool:
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.orientation.z = 0.7071068
        goal.pose.pose.orientation.w = 0.7071068

        def _fb_cb(fb_msg):
            now = time.monotonic()
            if now - self._last_fb_print >= 1.5:
                self._last_fb_print = now
                dist = fb_msg.feedback.distance_remaining
                print(f'[DEMO] Hedefe kalan mesafe: {dist:.2f} m', flush=True)

        print(f'[DEMO] Hedef gönderiliyor: map ({x:.2f}, {y:.2f})', flush=True)
        send_future = self._nav_client.send_goal_async(goal, feedback_callback=_fb_cb)
        while rclpy.ok() and not send_future.done():
            rclpy.spin_once(self, timeout_sec=0.1)

        goal_handle = send_future.result()
        if goal_handle is None or not goal_handle.accepted:
            print('[DEMO] HATA: Hedef Nav2 tarafından reddedildi!', flush=True)
            return False

        print('[DEMO] Hedef kabul edildi, araç ilerliyor...', flush=True)
        result_future = goal_handle.get_result_async()
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and not result_future.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)

        if not result_future.done():
            print('[DEMO] UYARI: Görev zaman aşımına uğradı, iptal ediliyor...', flush=True)
            cancel_future = goal_handle.cancel_goal_async()
            while rclpy.ok() and not cancel_future.done():
                rclpy.spin_once(self, timeout_sec=0.1)
            return False

        wrapped = result_future.result()
        print(f'[DEMO] Görev tamamlandı (status={wrapped.status}).', flush=True)
        return wrapped.status == 4  # SUCCEEDED

    def fetch_report(self, tag: str) -> None:
        if not self._report_client.wait_for_service(timeout_sec=3.0):
            print('[DEMO] /izci/get_nav_report servisi hazır değil.', flush=True)
            return
        req = GetNavReport.Request()
        req.save_plots = False
        req.output_dir = ''
        req.scenario_tag = tag
        fut = self._report_client.call_async(req)
        deadline = time.monotonic() + 5.0
        while rclpy.ok() and not fut.done() and time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=0.1)
        if fut.done() and fut.result() is not None:
            print(f'[DEMO] V&V Raporu: {fut.result().summary}', flush=True)


def _terminate_launch(proc: subprocess.Popen):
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
        try:
            if proc.poll() is None:
                os.killpg(os.getpgid(proc.pid), signal.SIGKILL)
        except Exception:
            pass


def main(args=None):
    parser = argparse.ArgumentParser(description='Tek komutlu İZCİ v2.0 Otonom Test/Demo')
    parser.add_argument('--mode', default='localization', choices=['localization', 'slam'])
    parser.add_argument('--planner', default='izci_astar', choices=['izci_astar', 'izci_dijkstra', 'smac2d'])
    parser.add_argument('--controller', default='izci_rpp', choices=['izci_rpp', 'nav2_rpp', 'mppi'])
    parser.add_argument('--x', type=float, default=6.2)
    parser.add_argument('--y', type=float, default=6.8)
    parser.add_argument('--headless', action='store_true', help='Gazebo ve RViz2 GUI açmadan çalıştır')
    cli_args, ros_args = parser.parse_known_args()

    if shutil.which('ros2') is None:
        print('HATA: ROS 2 ortamı source edilmemiş!', file=sys.stderr)
        sys.exit(1)

    launch_cmd = [
        'ros2', 'launch', 'izci_bringup', 'izci_tactical_autonomy.launch.py',
        f'mode:={cli_args.mode}',
        f'planner:={cli_args.planner}',
        f'controller:={cli_args.controller}',
        f'headless:={"true" if cli_args.headless else "false"}',
        f'use_rviz:={"false" if cli_args.headless else "true"}',
    ]

    print(f'[DEMO] Başlatılıyor: {" ".join(launch_cmd)}', flush=True)
    proc = subprocess.Popen(launch_cmd, start_new_session=True)

    rclpy.init(args=ros_args)
    runner = TacticalDemoRunner()

    try:
        print('[DEMO] /navigate_to_pose aksiyon sunucusu bekleniyor...', flush=True)
        if not runner.wait_for_nav2(timeout_sec=60.0):
            print('[DEMO] HATA: /navigate_to_pose 60 s içinde açılmadı.', flush=True)
            sys.exit(1)

        ok = runner.send_goal_and_wait(cli_args.x, cli_args.y, timeout_sec=120.0)
        runner.fetch_report(f'{cli_args.mode}_{cli_args.planner}_{cli_args.controller}')
        sys.exit(0 if ok else 2)
    except KeyboardInterrupt:
        print('\n[DEMO] Kullanıcı tarafından durduruldu.', flush=True)
    finally:
        runner.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        _terminate_launch(proc)


if __name__ == '__main__':
    main()
