import math

from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import Odometry, Path
import numpy as np
import rclpy
from rclpy.node import Node


# Kombine sınav parkuru referans kapıları (mission_course.sdf ile birebir aynı!)
DEFAULT_WAYPOINTS = [
    (0.0, 0.0),
    (4.0, 0.0),   # WP1: Asfalt düzlüğü sonu
    (7.0, 3.0),   # WP2: Çamur yaması çıkışı
    (3.0, 6.0),   # WP3: Çakıllı engebe çıkışı
    (0.0, 3.0),   # WP4: Yeşil hedef kapısı (GOAL)
]


def densify_waypoints(waypoints, spacing: float = 0.15) -> np.ndarray:
    """Kaba waypoint listesini düzenli aralıklı yoğun nokta dizisine çevirir."""
    pts = []
    for i in range(len(waypoints) - 1):
        p0 = np.array(waypoints[i], dtype=float)
        p1 = np.array(waypoints[i + 1], dtype=float)
        dist = float(np.linalg.norm(p1 - p0))
        n = max(1, int(math.ceil(dist / spacing)))
        for k in range(n):
            pts.append(p0 + (k / n) * (p1 - p0))
    pts.append(np.array(waypoints[-1], dtype=float))
    return np.array(pts, dtype=float)


def compute_pure_pursuit_cmd(
    x: float,
    y: float,
    yaw: float,
    path_pts: np.ndarray,
    lookahead_dist: float = 0.75,
    max_linear_vel: float = 0.65,
    max_angular_vel: float = 1.4,
    goal_tolerance: float = 0.25,
):
    """Pure Pursuit + adaptif viraj hızı kontrolcüsü.

    Returns:
        tuple: (linear_x, angular_z, goal_reached, lookahead_xy)
    """
    goal = path_pts[-1]
    dist_to_goal = float(math.hypot(goal[0] - x, goal[1] - y))
    if dist_to_goal <= goal_tolerance:
        return 0.0, 0.0, True, goal

    # Mevcut konuma en yakın rota noktasını bul, ardından lookahead mesafesindeki hedefi seç
    dists = np.linalg.norm(path_pts - np.array([x, y]), axis=1)
    closest_idx = int(np.argmin(dists))

    target = path_pts[-1]
    for idx in range(closest_idx, len(path_pts)):
        if float(math.hypot(path_pts[idx, 0] - x, path_pts[idx, 1] - y)) >= lookahead_dist:
            target = path_pts[idx]
            break

    # Hedef noktanın robot çerçevesindeki yön açısı alpha
    dx = target[0] - x
    dy = target[1] - y
    actual_ld = max(math.hypot(dx, dy), 1e-4)
    target_heading = math.atan2(dy, dx)
    alpha = math.atan2(math.sin(target_heading - yaw), math.cos(target_heading - yaw))

    # Adaptif hız: keskin virajda veya hedefe çok yaklaşınca yavaşla
    if abs(alpha) > math.radians(60.0):
        # Çok keskin sapmada yerinde dönerek rotaya hizalan
        v = 0.12
    elif abs(alpha) > math.radians(30.0):
        v = max_linear_vel * 0.55
    else:
        v = max_linear_vel

    if dist_to_goal < 0.8:
        v = min(v, max(0.20, max_linear_vel * (dist_to_goal / 0.8)))

    # Pure Pursuit eğrilik formülü: kappa = 2 * sin(alpha) / L_d -> omega = v * kappa
    curvature = (2.0 * math.sin(alpha)) / actual_ld
    w = v * curvature
    w = max(-max_angular_vel, min(max_angular_vel, w))

    return float(v), float(w), False, target


def _quat_to_yaw(q) -> float:
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


class PurePursuitFollower(Node):
    """Kapalı döngü Pure Pursuit rota takipçisi (EKF veya Noisy odometri kaynağıyla çalışır)."""

    def __init__(self):
        super().__init__('pure_pursuit_follower')

        self.odom_topic = str(self.declare_parameter('odom_topic', '/odometry/filtered').value)
        self.lookahead_dist = float(self.declare_parameter('lookahead_dist', 0.75).value)
        self.max_linear_vel = float(self.declare_parameter('max_linear_vel', 0.65).value)
        self.max_angular_vel = float(self.declare_parameter('max_angular_vel', 1.4).value)
        self.goal_tolerance = float(self.declare_parameter('goal_tolerance', 0.25).value)

        self.path_pts = densify_waypoints(DEFAULT_WAYPOINTS, spacing=0.15)
        self.pose = None
        self.goal_reached = False

        self.create_subscription(Odometry, self.odom_topic, self._on_odom, 10)
        self.cmd_pub = self.create_publisher(TwistStamped, '/izci/cmd_vel', 10)
        self.ref_path_pub = self.create_publisher(Path, '/izci/path_reference', 10)

        self.timer = self.create_timer(0.05, self._on_timer)  # 20 Hz kapalı döngü kontrol
        self.path_timer = self.create_timer(1.0, self._publish_ref_path)

        self.get_logger().info(
            f'PurePursuitFollower baslatildi (odom_topic={self.odom_topic}, '
            f'L_d={self.lookahead_dist:.2f} m, v_max={self.max_linear_vel:.2f} m/s)'
        )

    def _on_odom(self, msg: Odometry):
        p = msg.pose.pose.position
        yaw = _quat_to_yaw(msg.pose.pose.orientation)
        self.pose = (p.x, p.y, yaw)

    def _publish_ref_path(self):
        path = Path()
        path.header.stamp = self.get_clock().now().to_msg()
        path.header.frame_id = 'odom'
        for pt in self.path_pts:
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = float(pt[0])
            ps.pose.position.y = float(pt[1])
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.ref_path_pub.publish(path)

    def _on_timer(self):
        if self.pose is None:
            return

        x, y, yaw = self.pose
        if self.goal_reached:
            v, w = 0.0, 0.0
        else:
            v, w, reached, _ = compute_pure_pursuit_cmd(
                x, y, yaw, self.path_pts,
                lookahead_dist=self.lookahead_dist,
                max_linear_vel=self.max_linear_vel,
                max_angular_vel=self.max_angular_vel,
                goal_tolerance=self.goal_tolerance,
            )
            if reached:
                self.goal_reached = True
                self.get_logger().info(
                    f'HEDEF KAPISINA ULASILDI (tahmini konum: x={x:.2f}, y={y:.2f})!'
                )

        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x = float(v)
        msg.twist.angular.z = float(w)
        self.cmd_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = PurePursuitFollower()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
