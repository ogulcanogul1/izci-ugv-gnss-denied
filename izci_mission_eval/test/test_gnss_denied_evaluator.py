import math
import os
import time

from nav_msgs.msg import Odometry
import numpy as np
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from izci_mission_eval.gnss_denied_evaluator import (
    compute_drift_metrics,
    GnssDeniedEvaluator,
)
from izci_msgs.srv import GetDriftReport


def test_compute_drift_metrics_analytical():
    """Analitik örnek üzerinden RMSE, CEP50, Drift% ve İyileştirme% formüllerini doğrular."""
    # Düz X ekseninde 20.0 m yol: x = [0, 5, 10, 20]
    gt = np.array([[0.0, 0.0], [5.0, 0.0], [10.0, 0.0], [20.0, 0.0]])
    # Noisy hataları: [0.10, 0.20, 0.40, 0.50] m
    noisy = np.array([[0.0, 0.10], [5.0, 0.20], [10.0, 0.40], [20.0, 0.50]])
    # EKF hataları: yarısı kadar -> %50 iyileştirme!
    ekf = np.array([[0.0, 0.05], [5.0, 0.10], [10.0, 0.20], [20.0, 0.25]])

    m = compute_drift_metrics(gt, noisy, ekf)

    assert math.isclose(m['total_distance_m'], 20.0, abs_tol=1e-6)
    assert math.isclose(m['raw_rmse_m'], math.sqrt(0.115), abs_tol=1e-6)
    assert math.isclose(m['raw_cep50_m'], 0.30, abs_tol=1e-6)
    assert math.isclose(m['raw_drift_percent'], 2.5, abs_tol=1e-6)
    assert math.isclose(m['improvement_percent'], 50.0, abs_tol=1e-6)


def _make_odom(x: float, y: float) -> Odometry:
    msg = Odometry()
    msg.header.frame_id = 'odom'
    msg.pose.pose.position.x = float(x)
    msg.pose.pose.position.y = float(y)
    return msg


def test_evaluator_service_and_plot_generation(tmp_path):
    """Canlı GnssDeniedEvaluator servisini ve PNG grafik üretimini doğrular."""
    if not rclpy.ok():
        rclpy.init()

    evaluator = GnssDeniedEvaluator()
    tester = Node('evaluator_tester')

    pub_gt = tester.create_publisher(Odometry, '/izci/ground_truth/odom', 10)
    pub_noisy = tester.create_publisher(Odometry, '/izci/odom_noisy', 10)
    pub_ekf = tester.create_publisher(Odometry, '/odometry/filtered', 10)
    client = tester.create_client(GetDriftReport, '/izci/get_drift_report')

    executor = SingleThreadedExecutor()
    executor.add_node(evaluator)
    executor.add_node(tester)

    try:
        for _ in range(10):
            executor.spin_once(timeout_sec=0.05)
        assert client.wait_for_service(timeout_sec=2.0)

        # 5 senkron örnek gönder (EKF hatası Noisy'nin yarısı)
        for i in range(5):
            x = float(i * 2.0)
            pub_noisy.publish(_make_odom(x, 0.2 * i))
            pub_ekf.publish(_make_odom(x, 0.05 * i))
            executor.spin_once(timeout_sec=0.05)
            pub_gt.publish(_make_odom(x, 0.0))
            executor.spin_once(timeout_sec=0.05)

        req = GetDriftReport.Request()
        req.save_plots = True
        req.output_dir = str(tmp_path)
        future = client.call_async(req)

        deadline = time.monotonic() + 3.0
        while time.monotonic() < deadline and not future.done():
            executor.spin_once(timeout_sec=0.05)

        assert future.done()
        res = future.result()
        assert res.success
        assert res.total_distance_m > 0.0
        assert res.ekf_rmse_m < res.raw_rmse_m
        assert res.improvement_percent > 50.0
        assert os.path.isfile(os.path.join(str(tmp_path), 'trajectory_comparison.png'))
        assert os.path.isfile(os.path.join(str(tmp_path), 'error_over_time.png'))
    finally:
        executor.remove_node(evaluator)
        executor.remove_node(tester)
        evaluator.destroy_node()
        tester.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
