import json
import math
import os
import time

from izci_msgs.srv import GetNavReport
import numpy as np
from nav_msgs.msg import Odometry, Path
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


def align_trajectory_se2(gt_xy: np.ndarray, est_xy: np.ndarray) -> np.ndarray:
    """Başlangıç noktası farkına göre tahmin yörüngesini GT çerçevesine hizalar."""
    if len(gt_xy) == 0 or len(est_xy) == 0:
        return est_xy
    shift = gt_xy[0] - est_xy[0]
    return est_xy + shift


def compute_nav_metrics(
    gt_xy: np.ndarray,
    map_xy: np.ndarray,
    odom_xy: np.ndarray,
    plan_xy: np.ndarray,
    min_clearance_m: float,
    collision_count: int,
    align_initial: bool = True,
) -> dict:
    """ATE RMSE, Odom ATE RMSE ve Cross-Track RMSE metriklerini hesaplar."""
    if align_initial and len(gt_xy) > 0 and len(map_xy) > 0:
        map_aligned = align_trajectory_se2(gt_xy, map_xy)
    else:
        map_aligned = map_xy

    if align_initial and len(gt_xy) > 0 and len(odom_xy) > 0:
        odom_aligned = align_trajectory_se2(gt_xy, odom_xy)
    else:
        odom_aligned = odom_xy

    n_map = min(len(gt_xy), len(map_aligned))
    ate_rmse = (
        float(np.sqrt(np.mean(np.sum((gt_xy[:n_map] - map_aligned[:n_map]) ** 2, axis=1))))
        if n_map > 0
        else 0.0
    )

    n_odom = min(len(gt_xy), len(odom_aligned))
    odom_ate_rmse = (
        float(np.sqrt(np.mean(np.sum((gt_xy[:n_odom] - odom_aligned[:n_odom]) ** 2, axis=1))))
        if n_odom > 0
        else 0.0
    )

    cross_errs = []
    if len(plan_xy) > 0 and len(map_aligned) > 0:
        for pt in map_aligned:
            dists = np.linalg.norm(plan_xy - pt, axis=1)
            cross_errs.append(float(np.min(dists)))
    cross_track_rmse = float(np.sqrt(np.mean(np.square(cross_errs)))) if cross_errs else 0.0

    total_dist = (
        float(np.sum(np.linalg.norm(np.diff(gt_xy, axis=0), axis=1)))
        if len(gt_xy) > 1
        else 0.0
    )

    return {
        'total_distance_m': total_dist,
        'ate_rmse_m': ate_rmse,
        'odom_ate_rmse_m': odom_ate_rmse,
        'cross_track_rmse_m': cross_track_rmse,
        'min_obstacle_clearance_m': float(min_clearance_m),
        'collision_count': int(collision_count),
    }


class NavMissionEvaluator(Node):
    """v2.0 Nav2 görev metriklerini toplayıp /izci/get_nav_report servisiyle raporlar."""

    def __init__(self):
        super().__init__('nav_mission_evaluator')
        self._start_time = time.monotonic()
        self._gt_xy = []
        self._map_xy = []
        self._odom_xy = []
        self._plan_xy = np.empty((0, 2), dtype=float)
        self._latest_odom_xy = None
        self._min_clearance = float('inf')
        self._collision_count = 0

        self._tf_buffer = Buffer()
        self._tf_listener = TransformListener(self._tf_buffer, self)

        self.create_subscription(Odometry, '/izci/ground_truth/odom', self._gt_cb, 20)
        self.create_subscription(Odometry, '/odometry/filtered', self._odom_cb, 20)
        self.create_subscription(Path, '/plan', self._plan_cb, 10)
        self.create_subscription(LaserScan, '/scan', self._scan_cb, 10)

        self._srv = self.create_service(
            GetNavReport, '/izci/get_nav_report', self._handle_report
        )
        self.get_logger().info('NavMissionEvaluator hazır (/izci/get_nav_report)')

    def _odom_cb(self, msg: Odometry):
        self._latest_odom_xy = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _plan_cb(self, msg: Path):
        if msg.poses:
            self._plan_xy = np.array(
                [[p.pose.position.x, p.pose.position.y] for p in msg.poses],
                dtype=float,
            )

    def _scan_cb(self, msg: LaserScan):
        min_clear = float('inf')
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < msg.range_min or r > msg.range_max:
                continue
            theta = msg.angle_min + i * msg.angle_increment
            xb = r * math.cos(theta) + 0.100
            yb = r * math.sin(theta)
            # Dikdörtgen zırha (0.50 x 0.34 m) en yakın dış mesafe
            dx = max(0.0, abs(xb) - 0.25)
            dy = max(0.0, abs(yb) - 0.17)
            clear = math.hypot(dx, dy)
            if clear < min_clear:
                min_clear = clear

        if math.isfinite(min_clear):
            self._min_clearance = min(self._min_clearance, min_clear)
            if min_clear < 0.02:
                self._collision_count += 1

    def _gt_cb(self, msg: Odometry):
        self._gt_xy.append([msg.pose.pose.position.x, msg.pose.pose.position.y])
        if self._latest_odom_xy is not None:
            self._odom_xy.append(list(self._latest_odom_xy))
        try:
            tf_stamped = self._tf_buffer.lookup_transform(
                'map', 'base_footprint', rclpy.time.Time()
            )
            self._map_xy.append([
                tf_stamped.transform.translation.x,
                tf_stamped.transform.translation.y,
            ])
        except TransformException:
            if self._latest_odom_xy is not None:
                self._map_xy.append(list(self._latest_odom_xy))

    def _handle_report(self, request, response):
        gt_arr = np.array(self._gt_xy, dtype=float) if self._gt_xy else np.empty((0, 2))
        map_arr = np.array(self._map_xy, dtype=float) if self._map_xy else np.empty((0, 2))
        odom_arr = np.array(self._odom_xy, dtype=float) if self._odom_xy else np.empty((0, 2))
        min_clear = self._min_clearance if math.isfinite(self._min_clearance) else 99.0

        metrics = compute_nav_metrics(
            gt_arr, map_arr, odom_arr, self._plan_xy, min_clear, self._collision_count
        )

        response.success = True
        response.total_distance_m = metrics['total_distance_m']
        response.elapsed_time_sec = time.monotonic() - self._start_time
        response.ate_rmse_m = metrics['ate_rmse_m']
        response.odom_ate_rmse_m = metrics['odom_ate_rmse_m']
        response.cross_track_rmse_m = metrics['cross_track_rmse_m']
        response.min_obstacle_clearance_m = metrics['min_obstacle_clearance_m']
        response.collision_count = metrics['collision_count']
        response.recovery_count = 0
        response.waypoints_completed = 0
        response.summary = (
            f"[{request.scenario_tag}] ATE={response.ate_rmse_m:.3f}m, "
            f"OdomATE={response.odom_ate_rmse_m:.3f}m, "
            f"Clear={response.min_obstacle_clearance_m:.3f}m, "
            f"Collisions={response.collision_count}"
        )

        if request.save_plots and request.output_dir:
            os.makedirs(request.output_dir, exist_ok=True)
            with open(os.path.join(request.output_dir, 'metrics.json'), 'w', encoding='utf-8') as f:
                json.dump(metrics, f, indent=2)

        return response


def main(args=None):
    rclpy.init(args=args)
    node = NavMissionEvaluator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
