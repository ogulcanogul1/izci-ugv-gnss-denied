import math

from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.node import Node


class PatrolCommander(Node):
    """Tekrarlanabilir taktik devriye manevraları (square, figure8, slalom) üretir."""

    def __init__(self):
        super().__init__('patrol_commander')
        self.maneuver = str(self.declare_parameter('maneuver', 'figure8').value)
        self.linear_speed = float(self.declare_parameter('linear_speed', 0.6).value)
        self.angular_speed = float(self.declare_parameter('angular_speed', 0.5).value)
        self.duration_sec = float(self.declare_parameter('duration_sec', 30.0).value)

        self.cmd_pub = self.create_publisher(TwistStamped, '/izci/cmd_vel', 10)
        self.start_time = None
        self.finished = False
        # 20 Hz kontrol komutu yayını
        self.timer = self.create_timer(0.05, self._on_timer)

        self.get_logger().info(
            f'PatrolCommander baslatildi (maneuver={self.maneuver}, '
            f'v={self.linear_speed:.2f} m/s, w={self.angular_speed:.2f} rad/s, '
            f'duration={self.duration_sec:.1f} s)'
        )

    def _compute_command(self, elapsed: float):
        if elapsed >= self.duration_sec:
            return 0.0, 0.0, True

        if self.maneuver == 'straight_brake':
            # S1 / S3: Düz hızlanma + ani frenleme + tekrar hızlanma (boyuna/asimetrik kayma)
            phase = elapsed % 6.0
            if phase < 4.0:
                return self.linear_speed, 0.0, False
            return 0.0, 0.0, False

        if self.maneuver == 'spin_720':
            # S2: Yerinde saf açısal dönüş (720 derece = 4*pi rad @ 0.8 rad/s -> ~15.7s)
            return 0.0, 0.8, False

        if self.maneuver == 'figure8':
            # İlk yarı sola çember (+w), ikinci yarı sağa çember (-w)
            half = self.duration_sec / 2.0
            w = self.angular_speed if elapsed < half else -self.angular_speed
            return self.linear_speed, w, False

        if self.maneuver == 'square':
            # Her kenar: 4.0 s düz ileri + (pi/2 / w) 90 derece sola dönüş
            turn_dur = (math.pi / 2.0) / max(abs(self.angular_speed), 1e-3)
            cycle = elapsed % (4.0 + turn_dur)
            if cycle < 4.0:
                return self.linear_speed, 0.0, False
            return 0.0, self.angular_speed, False

        # 'slalom': sinüzoidal sağ/sol yılan manevrası
        w = self.angular_speed * math.sin(2.0 * math.pi * elapsed / 8.0)
        return self.linear_speed, w, False

    def _on_timer(self):
        now = self.get_clock().now()
        if self.start_time is None:
            # Simülasyon saati henüz başlamadıysa (t == 0) bekle
            if now.nanoseconds == 0:
                return
            self.start_time = now

        elapsed = (now - self.start_time).nanoseconds * 1e-9
        v, w, done = self._compute_command(elapsed)

        msg = TwistStamped()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x = float(v)
        msg.twist.angular.z = float(w)
        self.cmd_pub.publish(msg)

        if done and not self.finished:
            self.finished = True
            self.get_logger().info('Devriye gorevi tamamlandi, arac durduruldu.')


def main(args=None):
    rclpy.init(args=args)
    node = PatrolCommander()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
