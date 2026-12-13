import threading
import time

from geometry_msgs.msg import Point, TwistStamped
from izci_mission_eval.patrol_action_server import PatrolActionServer
from izci_msgs.action import PatrolMission
from nav_msgs.msg import Odometry
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node


def test_patrol_action_cancel_stops_robot():
    """1. noktadan sonra iptal edildiğinde result.canceled ve sıfır hız komutu doğrulanır."""
    rclpy.init()
    server = PatrolActionServer()
    tester = Node('patrol_action_tester')

    received_cmds = []
    tester.create_subscription(
        TwistStamped,
        '/cmd_vel_mission',
        lambda msg: received_cmds.append(msg),
        10,
    )
    odom_pub = tester.create_publisher(Odometry, '/odometry/filtered', 10)
    client = ActionClient(tester, PatrolMission, '/izci/patrol_mission')

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(server)
    executor.add_node(tester)

    spin_stop = threading.Event()

    def _spin():
        while not spin_stop.is_set() and rclpy.ok():
            executor.spin_once(timeout_sec=0.05)

    spin_thread = threading.Thread(target=_spin, daemon=True)
    spin_thread.start()

    try:
        assert client.wait_for_server(timeout_sec=5.0)

        def publish_odom(x: float, y: float):
            odom = Odometry()
            odom.header.frame_id = 'odom'
            odom.child_frame_id = 'base_footprint'
            odom.pose.pose.position.x = x
            odom.pose.pose.position.y = y
            odom.pose.pose.orientation.w = 1.0
            odom_pub.publish(odom)

        publish_odom(0.0, 0.0)
        time.sleep(0.15)

        goal = PatrolMission.Goal()
        goal.frame_id = 'odom'
        goal.waypoints = [Point(x=2.0, y=0.0, z=0.0), Point(x=2.0, y=3.0, z=0.0)]
        goal.max_linear_speed = 0.5
        goal.goal_tolerance_m = 0.2

        send_future = client.send_goal_async(goal)
        deadline = time.monotonic() + 5.0
        while not send_future.done() and time.monotonic() < deadline:
            time.sleep(0.05)
        goal_handle = send_future.result()
        assert goal_handle is not None and goal_handle.accepted

        # İlk hedefi tamamlat ve 2. hedefe giderken iptal et
        time.sleep(0.25)
        publish_odom(2.0, 0.0)
        time.sleep(0.25)

        cancel_future = goal_handle.cancel_goal_async()
        deadline = time.monotonic() + 5.0
        while not cancel_future.done() and time.monotonic() < deadline:
            time.sleep(0.05)

        result_future = goal_handle.get_result_async()
        deadline = time.monotonic() + 5.0
        while not result_future.done() and time.monotonic() < deadline:
            time.sleep(0.05)

        wrapped = result_future.result()
        assert wrapped is not None
        assert wrapped.result.canceled is True
        assert wrapped.result.success is False
        assert wrapped.result.waypoints_completed >= 1
        assert len(received_cmds) > 0
        assert abs(received_cmds[-1].twist.linear.x) < 1e-6
        assert abs(received_cmds[-1].twist.angular.z) < 1e-6
    finally:
        spin_stop.set()
        spin_thread.join(timeout=2.0)
        client.destroy()
        tester.destroy_node()
        server.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
