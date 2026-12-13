import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from izci_msgs.srv import GetTransform


def transform_stamped_to_matrix(tf_msg) -> np.ndarray:
    """TransformStamped mesajını 4x4 homojen dönüşüm matrisine [R t; 0 1] çevirir."""
    t = tf_msg.transform.translation
    q = tf_msg.transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w

    rot = np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w),       2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w),       1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w),       2.0 * (y * z + x * w),       1.0 - 2.0 * (x * x + y * y)],
    ], dtype=float)

    mat = np.eye(4, dtype=float)
    mat[:3, :3] = rot
    mat[:3, 3] = [t.x, t.y, t.z]
    return mat


def transform_point(tf_msg, point_xyz) -> np.ndarray:
    """Child frame'deki 3B noktayı TransformStamped kullanarak target frame'e taşır."""
    mat = transform_stamped_to_matrix(tf_msg)
    p_hom = np.array([point_xyz[0], point_xyz[1], point_xyz[2], 1.0], dtype=float)
    return (mat @ p_hom)[:3]


class TfMastInspector(Node):
    """TF2 dönüşüm ağacını dinler ve /izci/get_transform servisini sunar."""

    def __init__(self):
        super().__init__('tf_mast_inspector')
        # TF2 geçmiş tamponu ve /tf + /tf_static dinleyicisi
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # İstenen iki frame arasındaki dönüşümü döndüren servis sunucusu
        self.srv = self.create_service(
            GetTransform,
            '/izci/get_transform',
            self._handle_get_transform,
        )
        self.get_logger().info('TfMastInspector hazir: /izci/get_transform servisi aktif.')

    def _handle_get_transform(self, request, response):
        try:
            # Time() = en güncel mevcut dönüşüm; 0.5s zaman aşımı
            tf_stamped = self.tf_buffer.lookup_transform(
                request.frame_id,
                request.child_frame_id,
                Time(),
                timeout=Duration(seconds=0.5),
            )
            response.transform = tf_stamped
            response.success = True
            response.message = f'{request.frame_id} -> {request.child_frame_id} basarili.'
        except TransformException as exc:
            response.success = False
            response.message = f'TF donusumu alinamadi: {exc}'
            self.get_logger().warning(response.message)
        return response


def main(args=None):
    rclpy.init(args=args)
    node = TfMastInspector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
