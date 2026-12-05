import json
import math
import os

from geometry_msgs.msg import PoseStamped
import matplotlib
matplotlib.use('Agg')  # Ekransız (headless) PNG üretimi için zorunlu
import matplotlib.pyplot as plt
from nav_msgs.msg import Odometry, Path
import numpy as np
import rclpy
from rclpy.node import Node

from izci_msgs.srv import GetDriftReport


def quat_to_yaw(q) -> float:
    """Quaternion (x, y, z, w) -> Z ekseni yaw açısı (rad)."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def wrap_angle_array(angles: np.ndarray) -> np.ndarray:
    """Açı farklarını [-pi, pi] aralığına sarar."""
    return np.arctan2(np.sin(angles), np.cos(angles))


def compute_drift_metrics(
    gt_xy: np.ndarray,
    noisy_xy: np.ndarray,
    ekf_xy: np.ndarray,
    gt_yaw: np.ndarray = None,
    noisy_yaw: np.ndarray = None,
    ekf_yaw: np.ndarray = None,
    ekf_cov_xy: np.ndarray = None,
) -> dict:
    """Ground truth, gürültülü odometri ve EKF için V&V metriklerini hesaplar.

    Metrikler:
    - ATE RMSE (Konum), CEP50, Drift %, İyileştirme %
    - Yaw RMSE [deg] (yönelim hatası)
    - RPE [m] (Relative Pose Error — yerel pencere sapması)
    - Mean NEES (2B konum kovaryans tutarlılığı; ideal ~2.0)
    - has_nan (sayısal kararlılık kontrolü)
    """
    gt = np.asarray(gt_xy, dtype=float)
    noisy = np.asarray(noisy_xy, dtype=float)
    ekf = np.asarray(ekf_xy, dtype=float)

    if len(gt) < 2 or len(noisy) != len(gt) or len(ekf) != len(gt):
        raise ValueError('Yorunge dizileri esit uzunlukta ve en az 2 ornekli olmalidir.')

    has_nan = bool(
        np.isnan(gt).any() or np.isnan(noisy).any() or np.isnan(ekf).any()
        or np.isinf(ekf).any()
    )

    diffs = np.diff(gt, axis=0)
    total_distance = float(np.sum(np.linalg.norm(diffs, axis=1)))

    raw_errors = np.linalg.norm(noisy - gt, axis=1)
    ekf_errors = np.linalg.norm(ekf - gt, axis=1)

    raw_rmse = float(np.sqrt(np.mean(raw_errors ** 2)))
    ekf_rmse = float(np.sqrt(np.mean(ekf_errors ** 2)))

    raw_cep50 = float(np.median(raw_errors))
    ekf_cep50 = float(np.median(ekf_errors))

    denom_dist = max(total_distance, 1e-9)
    raw_drift_pct = float((raw_errors[-1] / denom_dist) * 100.0)
    ekf_drift_pct = float((ekf_errors[-1] / denom_dist) * 100.0)

    if raw_rmse > 1e-9:
        improvement_pct = float(((raw_rmse - ekf_rmse) / raw_rmse) * 100.0)
    else:
        improvement_pct = 0.0

    # RPE (Relative Pose Error): delta = 10 örnek (~0.2s–0.5s pencere) göreli yer değiştirme hatası
    step = min(10, len(gt) - 1)
    d_gt = gt[step:] - gt[:-step]
    d_noisy = noisy[step:] - noisy[:-step]
    d_ekf = ekf[step:] - ekf[:-step]
    raw_rpe = float(np.sqrt(np.mean(np.sum((d_noisy - d_gt) ** 2, axis=1))))
    ekf_rpe = float(np.sqrt(np.mean(np.sum((d_ekf - d_gt) ** 2, axis=1))))

    # Yaw RMSE [deg]
    raw_yaw_rmse_deg = 0.0
    ekf_yaw_rmse_deg = 0.0
    if gt_yaw is not None and noisy_yaw is not None and ekf_yaw is not None:
        raw_dyaw = wrap_angle_array(np.asarray(noisy_yaw) - np.asarray(gt_yaw))
        ekf_dyaw = wrap_angle_array(np.asarray(ekf_yaw) - np.asarray(gt_yaw))
        raw_yaw_rmse_deg = float(np.degrees(np.sqrt(np.mean(raw_dyaw ** 2))))
        ekf_yaw_rmse_deg = float(np.degrees(np.sqrt(np.mean(ekf_dyaw ** 2))))

    # 2B Konum NEES: e^T * P_xy^-1 * e (kovaryans tutarlılığı; 2 DoF için ideal ~2.0)
    ekf_mean_nees = 0.0
    if ekf_cov_xy is not None and len(ekf_cov_xy) == len(gt):
        nees_vals = []
        for err_vec, cov2 in zip(ekf - gt, ekf_cov_xy):
            det = cov2[0, 0] * cov2[1, 1] - cov2[0, 1] * cov2[1, 0]
            if det > 1e-12:
                inv_cov = np.linalg.inv(cov2)
                nees_vals.append(float(err_vec @ inv_cov @ err_vec))
        if nees_vals:
            ekf_mean_nees = float(np.mean(nees_vals))

    return {
        'total_distance_m': total_distance,
        'raw_rmse_m': raw_rmse,
        'ekf_rmse_m': ekf_rmse,
        'raw_drift_percent': raw_drift_pct,
        'ekf_drift_percent': ekf_drift_pct,
        'raw_cep50_m': raw_cep50,
        'ekf_cep50_m': ekf_cep50,
        'improvement_percent': improvement_pct,
        'raw_rpe_m': raw_rpe,
        'ekf_rpe_m': ekf_rpe,
        'raw_yaw_rmse_deg': raw_yaw_rmse_deg,
        'ekf_yaw_rmse_deg': ekf_yaw_rmse_deg,
        'ekf_mean_nees': ekf_mean_nees,
        'has_nan': has_nan,
        'num_samples': int(len(gt)),
        'raw_errors': raw_errors,
        'ekf_errors': ekf_errors,
    }


def save_benchmark_plots(
    output_dir: str,
    gt_xy: np.ndarray,
    noisy_xy: np.ndarray,
    ekf_xy: np.ndarray,
    metrics: dict,
):
    """3'lü yörünge karşılaştırması, hata grafiği ve JSON metriklerini kaydeder."""
    os.makedirs(output_dir, exist_ok=True)

    # JSON metrik + ham yörünge özeti (V&V Test Harness ve Dashboard için)
    json_payload = {k: v for k, v in metrics.items() if k not in ('raw_errors', 'ekf_errors')}
    json_payload['gt_xy'] = gt_xy.tolist()
    json_payload['noisy_xy'] = noisy_xy.tolist()
    json_payload['ekf_xy'] = ekf_xy.tolist()
    with open(os.path.join(output_dir, 'metrics.json'), 'w', encoding='utf-8') as f:
        json.dump(json_payload, f, indent=2)

    # 1) 2B Yörünge Karşılaştırması
    fig, ax = plt.subplots(figsize=(8, 7), dpi=150)
    ax.plot(gt_xy[:, 0], gt_xy[:, 1], 'g-', linewidth=2.2, label='Ground Truth (Hakem)')
    ax.plot(noisy_xy[:, 0], noisy_xy[:, 1], 'r--', linewidth=1.8,
            label=f"Noisy Odom (RMSE={metrics['raw_rmse_m']:.3f} m)")
    ax.plot(ekf_xy[:, 0], ekf_xy[:, 1], 'b-', linewidth=2.0,
            label=f"EKF Fusion (RMSE={metrics['ekf_rmse_m']:.3f} m)")
    ax.set_title(
        f"IZCI GNSS-Denied Yorunge Karsilastirmasi "
        f"(Iyilestirme: {metrics['improvement_percent']:.1f}%, Yaw RMSE: {metrics['ekf_yaw_rmse_deg']:.2f} deg)"
    )
    ax.set_xlabel('X [m]')
    ax.set_ylabel('Y [m]')
    ax.axis('equal')
    ax.grid(True, linestyle=':', alpha=0.6)
    ax.legend()
    fig.tight_layout()
    fig.savefig(os.path.join(output_dir, 'trajectory_comparison.png'))
    plt.close(fig)

    # 2) Örnek Bazlı Konum Hatası Grafiği
    steps = np.arange(len(metrics['raw_errors']))
    fig, ax = plt.subplots(figsize=(8, 4.5), dpi=150)
    ax.plot(steps, metrics['raw_errors'], 'r--', linewidth=1.6,
            label=f"Noisy Odom (CEP50={metrics['raw_cep50_m']:.3f} m)")
    ax.plot(steps, metrics['ekf_errors'], 'b-', linewidth=2.0,
            label=f"EKF Fusion (CEP50={metrics['ekf_cep50_m']:.3f} m, NEES={metrics['ekf_mean_nees']:.2f})")
    ax.set_title('Konum Hatasi Gelisimi (Ground Truth Referansina Gore)')
    ax.set_xlabel('Ornek Indeksi')
    ax.set_ylabel('Oklid Hata [m]')
    ax.grid(True, linestyle=':', alpha=0.6)
    ax.legend()
    fig.tight_layout()
    fig.savefig(os.path.join(output_dir, 'error_over_time.png'))
    plt.close(fig)


class GnssDeniedEvaluator(Node):
    """3'lü yörüngeyi (GT, Noisy, EKF) kaydeder, RViz2 Path yayınlar ve GetDriftReport sunar."""

    def __init__(self):
        super().__init__('gnss_denied_evaluator')

        self.gt_samples = []
        self.noisy_samples = []
        self.ekf_samples = []
        self.gt_yaws = []
        self.noisy_yaws = []
        self.ekf_yaws = []
        self.ekf_covs = []

        self.gt_origin = None
        self.noisy_origin = None
        self.ekf_origin = None
        self.latest_noisy = None
        self.latest_ekf = None

        self.path_gt = Path()
        self.path_gt.header.frame_id = 'odom'
        self.path_noisy = Path()
        self.path_noisy.header.frame_id = 'odom'
        self.path_ekf = Path()
        self.path_ekf.header.frame_id = 'odom'

        self.create_subscription(Odometry, '/izci/ground_truth/odom', self._on_gt, 10)
        self.create_subscription(Odometry, '/izci/odom_noisy', self._on_noisy, 10)
        self.create_subscription(Odometry, '/odometry/filtered', self._on_ekf, 10)

        self.pub_path_gt = self.create_publisher(Path, '/izci/path_gt', 10)
        self.pub_path_noisy = self.create_publisher(Path, '/izci/path_noisy', 10)
        self.pub_path_ekf = self.create_publisher(Path, '/izci/path_ekf', 10)

        self.srv = self.create_service(
            GetDriftReport,
            '/izci/get_drift_report',
            self._handle_get_drift_report,
        )
        self.get_logger().info('GnssDeniedEvaluator (V&V Edition) hazir: /izci/get_drift_report aktif.')

    @staticmethod
    def _to_pose_stamped(odom_msg: Odometry, x: float, y: float) -> PoseStamped:
        ps = PoseStamped()
        ps.header = odom_msg.header
        ps.header.frame_id = 'odom'
        ps.pose = odom_msg.pose.pose
        ps.pose.position.x = x
        ps.pose.position.y = y
        ps.pose.position.z = 0.0
        return ps

    def _on_noisy(self, msg: Odometry):
        p = msg.pose.pose.position
        yaw = quat_to_yaw(msg.pose.pose.orientation)
        if self.noisy_origin is None:
            self.noisy_origin = (p.x, p.y, yaw)
        self.latest_noisy = (
            p.x - self.noisy_origin[0],
            p.y - self.noisy_origin[1],
            yaw - self.noisy_origin[2],
            msg,
        )

    def _on_ekf(self, msg: Odometry):
        p = msg.pose.pose.position
        yaw = quat_to_yaw(msg.pose.pose.orientation)
        if self.ekf_origin is None:
            self.ekf_origin = (p.x, p.y, yaw)
        cov = msg.pose.covariance
        cov_xy = np.array([[cov[0], cov[1]], [cov[6], cov[7]]], dtype=float)
        self.latest_ekf = (
            p.x - self.ekf_origin[0],
            p.y - self.ekf_origin[1],
            yaw - self.ekf_origin[2],
            cov_xy,
            msg,
        )

    def _on_gt(self, msg: Odometry):
        p = msg.pose.pose.position
        yaw = quat_to_yaw(msg.pose.pose.orientation)
        if self.gt_origin is None:
            self.gt_origin = (p.x, p.y, yaw)
        gt_x = p.x - self.gt_origin[0]
        gt_y = p.y - self.gt_origin[1]
        gt_yaw = yaw - self.gt_origin[2]

        if self.latest_noisy is None or self.latest_ekf is None:
            return

        nx, ny, nyaw, n_msg = self.latest_noisy
        ex, ey, eyaw, ecov, e_msg = self.latest_ekf

        self.gt_samples.append((gt_x, gt_y))
        self.noisy_samples.append((nx, ny))
        self.ekf_samples.append((ex, ey))
        self.gt_yaws.append(gt_yaw)
        self.noisy_yaws.append(nyaw)
        self.ekf_yaws.append(eyaw)
        self.ekf_covs.append(ecov)

        self.path_gt.header.stamp = msg.header.stamp
        self.path_gt.poses.append(self._to_pose_stamped(msg, gt_x, gt_y))
        self.pub_path_gt.publish(self.path_gt)

        self.path_noisy.header.stamp = msg.header.stamp
        self.path_noisy.poses.append(self._to_pose_stamped(n_msg, nx, ny))
        self.pub_path_noisy.publish(self.path_noisy)

        self.path_ekf.header.stamp = msg.header.stamp
        self.path_ekf.poses.append(self._to_pose_stamped(e_msg, ex, ey))
        self.pub_path_ekf.publish(self.path_ekf)

    def _handle_get_drift_report(self, request, response):
        if len(self.gt_samples) < 2:
            response.success = False
            response.summary = 'Yeterli senkron ornek toplanmadi (en az 2 ornek gerekli).'
            return response

        gt_arr = np.array(self.gt_samples, dtype=float)
        noisy_arr = np.array(self.noisy_samples, dtype=float)
        ekf_arr = np.array(self.ekf_samples, dtype=float)

        metrics = compute_drift_metrics(
            gt_arr, noisy_arr, ekf_arr,
            gt_yaw=np.array(self.gt_yaws, dtype=float),
            noisy_yaw=np.array(self.noisy_yaws, dtype=float),
            ekf_yaw=np.array(self.ekf_yaws, dtype=float),
            ekf_cov_xy=np.array(self.ekf_covs, dtype=float),
        )

        response.total_distance_m = metrics['total_distance_m']
        response.raw_rmse_m = metrics['raw_rmse_m']
        response.ekf_rmse_m = metrics['ekf_rmse_m']
        response.raw_drift_percent = metrics['raw_drift_percent']
        response.ekf_drift_percent = metrics['ekf_drift_percent']
        response.raw_cep50_m = metrics['raw_cep50_m']
        response.ekf_cep50_m = metrics['ekf_cep50_m']
        response.improvement_percent = metrics['improvement_percent']
        response.success = True

        if request.save_plots and request.output_dir:
            save_benchmark_plots(request.output_dir, gt_arr, noisy_arr, ekf_arr, metrics)

        response.summary = (
            f"Dist={metrics['total_distance_m']:.2f}m | "
            f"ATE RMSE: Noisy={metrics['raw_rmse_m']:.3f}m -> EKF={metrics['ekf_rmse_m']:.3f}m ({metrics['improvement_percent']:.1f}%) | "
            f"Yaw RMSE: Noisy={metrics['raw_yaw_rmse_deg']:.2f}deg -> EKF={metrics['ekf_yaw_rmse_deg']:.2f}deg | "
            f"RPE: {metrics['ekf_rpe_m']:.4f}m | NEES={metrics['ekf_mean_nees']:.2f}"
        )
        self.get_logger().info(response.summary)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = GnssDeniedEvaluator()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
