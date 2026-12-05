import math
import time

from geometry_msgs.msg import TransformStamped
import numpy as np
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from tf2_ros import StaticTransformBroadcaster

from izci_mission_eval.tf_mast_inspector import TfMastInspector, transform_point
from izci_msgs.srv import GetTransform


def _make_tf(parent: str, child: str, xyz, yaw: float = 0.0) -> TransformStamped:
    """Test amaçlı TransformStamped oluşturur (yalnızca Z ekseni yaw dönüşlü)."""
    t = TransformStamped()
    t.header.frame_id = parent
    t.child_frame_id = child
    t.transform.translation.x = float(xyz[0])
    t.transform.translation.y = float(xyz[1])
    t.transform.translation.z = float(xyz[2])
    t.transform.rotation.x = 0.0
    t.transform.rotation.y = 0.0
    t.transform.rotation.z = math.sin(yaw / 2.0)
    t.transform.rotation.w = math.cos(yaw / 2.0)
    return t


@pytest.fixture(scope='module')
def ros_context():
    if not rclpy.ok():
        rclpy.init()
    yield
    if rclpy.ok():
        rclpy.shutdown()


def _call_get_transform(executor, client, frame_id: str, child_frame_id: str):
    """call_async kullanarak deadlock olmadan GetTransform servisini çağırır."""
    req = GetTransform.Request()
    req.frame_id = frame_id
    req.child_frame_id = child_frame_id
    future = client.call_async(req)

    deadline = time.monotonic() + 3.0
    while time.monotonic() < deadline and not future.done():
        executor.spin_once(timeout_sec=0.05)

    assert future.done(), 'GetTransform servisi zaman asimina ugradi!'
    return future.result()


def test_mast_chain_and_hand_calculation(ros_context):
    """İZCİ kule TF zincirini ve (x=2, y=1, yaw=90 deg) el hesabını doğrular."""
    inspector = TfMastInspector()
    client_node = Node('tf_mast_inspector_tester')
    broadcaster = StaticTransformBroadcaster(client_node)

    # İZCİ izci_core.xacro geometrisi + odom -> base_footprint (2, 1, 90 derece)
    broadcaster.sendTransform([
        _make_tf('odom', 'base_footprint', (2.0, 1.0, 0.0), yaw=math.pi / 2.0),
        _make_tf('base_footprint', 'base_link', (0.0, 0.0, 0.110)),
        _make_tf('base_link', 'sensor_mast_link', (0.100, 0.0, 0.070)),
        _make_tf('sensor_mast_link', 'eo_camera_link', (0.0, 0.0, 0.180)),
    ])

    client = client_node.create_client(GetTransform, '/izci/get_transform')
    executor = SingleThreadedExecutor()
    executor.add_node(inspector)
    executor.add_node(client_node)

    try:
        # Servis ve /tf_static mesajlarının iletilmesi için kısa spin
        for _ in range(10):
            executor.spin_once(timeout_sec=0.05)
        assert client.wait_for_service(timeout_sec=2.0)

        # 1) base_footprint -> eo_camera_link: beklenen (0.100, 0.000, 0.360) m
        res_mast = _call_get_transform(executor, client, 'base_footprint', 'eo_camera_link')
        assert res_mast.success
        tr = res_mast.transform.transform.translation
        assert np.allclose([tr.x, tr.y, tr.z], [0.100, 0.000, 0.360], atol=1e-6)

        # 2) El hesabı sağlaması: kameranın 3.0 m önündeki hedefin odom koordinatı
        #    Beklenen: (2.000, 4.100, 0.360) m
        res_odom_cam = _call_get_transform(executor, client, 'odom', 'eo_camera_link')
        assert res_odom_cam.success
        target_in_odom = transform_point(res_odom_cam.transform, [3.0, 0.0, 0.0])
        assert np.allclose(target_in_odom, [2.000, 4.100, 0.360], atol=1e-6)

        # 3) Olmayan bir frame istendiğinde success=False dönmeli
        res_missing = _call_get_transform(executor, client, 'odom', 'non_existent_frame')
        assert not res_missing.success
    finally:
        executor.remove_node(inspector)
        executor.remove_node(client_node)
        inspector.destroy_node()
        client_node.destroy_node()
