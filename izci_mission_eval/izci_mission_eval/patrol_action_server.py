import math
import threading
import time

from geometry_msgs.msg import TwistStamped
from izci_msgs.action import PatrolMission
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node


class PatrolActionServer(Node):
    """İptal edilebilir (preemptable) /izci/patrol_mission Action Server düğümü."""

    def __init__(self):
        super().__init__('patrol_action_server')

        # Dinlenen odometri topiği (varsayılan EKF çıktısı)
        self.declare_parameter('odom_topic', '/odometry/filtered')
        odom_topic = self.get_parameter('odom_topic').get_parameter_value().string_value

        self._cb_group = ReentrantCallbackGroup()
        self._odom_lock = threading.Lock()
        self._pose = None  # (x, y, yaw)
        self._current_vx = 0.0

        self._odom_sub = self.create_subscription(
            Odometry,
            odom_topic,
            self._odom_callback,
            10,
            callback_group=self._cb_group,
        )

        self._cmd_pub = self.create_publisher(TwistStamped, '/cmd_vel_mission', 10)

        self._action_server = ActionServer(
            self,
            PatrolMission,
            '/izci/patrol_mission',
            execute_callback=self._execute_callback,
            goal_callback=self._goal_callback,
            cancel_callback=self._cancel_callback,
            callback_group=self._cb_group,
        )

        self.get_logger().info(f'PatrolActionServer hazır (odom_topic={odom_topic})')

    def _odom_callback(self, msg: Odometry):
        q = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        yaw = math.atan2(siny_cosp, cosy_cosp)

        with self._odom_lock:
            self._pose = (
                msg.pose.pose.position.x,
                msg.pose.pose.position.y,
                yaw,
            )
            self._current_vx = msg.twist.twist.linear.x

    def _goal_callback(self, goal_request: PatrolMission.Goal) -> GoalResponse:
        if not goal_request.waypoints:
            self.get_logger().warn('Boş waypoint listesi reddedildi.')
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def _cancel_callback(self, _goal_handle) -> CancelResponse:
        self.get_logger().info('Görev iptal isteği alındı, kabul ediliyor.')
        return CancelResponse.ACCEPT

    def _publish_cmd(self, linear_x: float, angular_z: float):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x = float(linear_x)
        msg.twist.angular.z = float(angular_z)
        self._cmd_pub.publish(msg)

    def _execute_callback(self, goal_handle):
        waypoints = goal_handle.request.waypoints
        max_speed = max(0.05, float(goal_handle.request.max_linear_speed or 0.5))
        tolerance = max(0.05, float(goal_handle.request.goal_tolerance_m or 0.20))

        start_time = time.monotonic()
        total_distance = 0.0
        prev_xy = None
        completed = 0

        feedback = PatrolMission.Feedback()
        result = PatrolMission.Result()

        for idx, wp in enumerate(waypoints):
            while rclpy.ok():
                if goal_handle.is_cancel_requested:
                    self._publish_cmd(0.0, 0.0)
                    goal_handle.canceled()
                    result.success = False
                    result.canceled = True
                    result.waypoints_completed = completed
                    result.total_distance_m = total_distance
                    result.elapsed_time_sec = time.monotonic() - start_time
                    result.message = 'Görev operatör tarafından iptal edildi.'
                    return result

                with self._odom_lock:
                    pose = self._pose
                    current_vx = self._current_vx

                if pose is None:
                    self._publish_cmd(0.0, 0.0)
                    time.sleep(0.1)
                    continue

                x, y, yaw = pose
                if prev_xy is not None:
                    total_distance += math.hypot(x - prev_xy[0], y - prev_xy[1])
                prev_xy = (x, y)

                dx = wp.x - x
                dy = wp.y - y
                dist = math.hypot(dx, dy)

                if dist <= tolerance:
                    completed += 1
                    break

                target_yaw = math.atan2(dy, dx)
                angle_err = math.atan2(
                    math.sin(target_yaw - yaw), math.cos(target_yaw - yaw)
                )
                omega = max(-1.5, min(1.5, 2.0 * angle_err))
                if abs(angle_err) > 0.6:
                    vx = 0.0
                else:
                    vx = min(max_speed, 0.8 * dist) * math.cos(angle_err)
                    vx = max(0.0, min(max_speed, vx))

                self._publish_cmd(vx, omega)

                feedback.current_waypoint_index = idx
                feedback.distance_to_current_goal_m = dist
                feedback.total_distance_traveled_m = total_distance
                feedback.current_linear_speed_mps = current_vx
                feedback.status_text = f'WP {idx + 1}/{len(waypoints)} hedefine ilerleniyor'
                goal_handle.publish_feedback(feedback)

                time.sleep(0.1)

        self._publish_cmd(0.0, 0.0)
        goal_handle.succeed()
        result.success = True
        result.canceled = False
        result.waypoints_completed = completed
        result.total_distance_m = total_distance
        result.elapsed_time_sec = time.monotonic() - start_time
        result.message = 'Tüm devriye noktaları tamamlandı.'
        return result


def main(args=None):
    rclpy.init(args=args)
    node = PatrolActionServer()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
