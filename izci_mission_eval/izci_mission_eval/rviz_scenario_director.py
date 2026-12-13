import math
import subprocess

from geometry_msgs.msg import PointStamped
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker, MarkerArray


def _make_barricade_sdf(name: str) -> str:
    return (
        f"<sdf version='1.9'>"
        f"<model name='{name}'>"
        f"<static>true</static>"
        f"<link name='link'>"
        f"<collision name='col'><geometry><box><size>0.60 0.60 0.80</size></box></geometry></collision>"
        f"<visual name='vis'><geometry><box><size>0.60 0.60 0.80</size></box></geometry>"
        f"<material><ambient>0.9 0.35 0.05 1</ambient><diffuse>1.0 0.4 0.05 1</diffuse></material>"
        f"</visual></link></model></sdf>"
    )


class RvizScenarioDirector(Node):
    """RViz2 Publish Point (/clicked_point) ile Gazebo Harmonic'te canlı barikat ekler/siler."""

    def __init__(self):
        super().__init__('rviz_scenario_director')
        self.declare_parameter('world_name', 'tactical_compound')
        self._world_name = self.get_parameter('world_name').get_parameter_value().string_value
        self._barricades = {}
        self._counter = 0

        self._sub = self.create_subscription(
            PointStamped, '/clicked_point', self._on_clicked_point, 10
        )
        self._marker_pub = self.create_publisher(
            MarkerArray, '/izci/active_barricades', 10
        )
        self.get_logger().info(
            f'RvizScenarioDirector hazır (world={self._world_name}, topic=/clicked_point)'
        )

    def _on_clicked_point(self, msg: PointStamped):
        x = msg.point.x
        y = msg.point.y

        # Mevcut bir barikata < 0.55 m yakınsa sil
        for name, (bx, by) in list(self._barricades.items()):
            if math.hypot(x - bx, y - by) < 0.55:
                self.get_logger().info(f'Barikat kaldırılıyor: {name}')
                try:
                    subprocess.run(
                        [
                            'ros2', 'run', 'ros_gz_sim', 'remove',
                            '--ros-args', '-p', f'world:={self._world_name}',
                            '-p', f'entity_name:={name}',
                        ],
                        timeout=4.0,
                        check=False,
                    )
                    del self._barricades[name]
                except subprocess.TimeoutExpired:
                    self.get_logger().warn(f'Barikat silme zaman aşımı: {name}')
                self._publish_markers(msg.header.stamp)
                return

        self._counter += 1
        name = f'tactical_barricade_{self._counter}'
        sdf_xml = _make_barricade_sdf(name)
        self.get_logger().info(f'Barikat indiriliyor: {name} @ ({x:.2f}, {y:.2f})')
        try:
            subprocess.run(
                [
                    'ros2', 'run', 'ros_gz_sim', 'create',
                    '-world', self._world_name,
                    '-name', name,
                    '-string', sdf_xml,
                    '-x', f'{x:.3f}',
                    '-y', f'{y:.3f}',
                    '-z', '0.40',
                ],
                timeout=4.0,
                check=False,
            )
            self._barricades[name] = (x, y)
        except subprocess.TimeoutExpired:
            self.get_logger().warn(f'Barikat spawn zaman aşımı: {name}')

        self._publish_markers(msg.header.stamp)

    def _publish_markers(self, stamp):
        array = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        array.markers.append(clear)

        for idx, (name, (bx, by)) in enumerate(self._barricades.items(), start=1):
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = stamp
            m.ns = 'active_barricades'
            m.id = idx
            m.type = Marker.CUBE
            m.action = Marker.ADD
            m.pose.position.x = bx
            m.pose.position.y = by
            m.pose.position.z = 0.40
            m.pose.orientation.w = 1.0
            m.scale.x = 0.60
            m.scale.y = 0.60
            m.scale.z = 0.80
            m.color.a = 0.85
            m.color.r = 1.0
            m.color.g = 0.35
            m.color.b = 0.05
            array.markers.append(m)

        self._marker_pub.publish(array)


def main(args=None):
    rclpy.init(args=args)
    node = RvizScenarioDirector()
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
