import threading
import time
from unittest.mock import Mock, patch

import rclpy
from dli_power_switch.dli_power_switch_node import control_outlet, monitor_outlets
from dli_power_switch_msgs.msg import OutletStatus
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool


def test_control_recovers_after_http_error():
    node, client = Mock(), Mock()
    client.set_outlet_state.side_effect = [OSError('switch offline'), None]

    control_outlet(node, client, 3, Bool(data=True))
    node.get_logger().error.assert_called_once()
    node.get_logger().info.assert_not_called()

    control_outlet(node, client, 3, Bool(data=False))
    client.set_outlet_state.assert_called_with(2, False)
    node.get_logger().info.assert_called_once()


def test_monitor_outlets_serializes_client_and_latches_startup_status():
    overlap = []
    in_flight = 0
    guard = threading.Lock()
    state = {0: True}
    polled = threading.Event()
    switched = threading.Event()

    class TrackingClient:
        def __init__(self, address, username, password):
            pass

        def _enter(self):
            nonlocal in_flight
            with guard:
                in_flight += 1
                if in_flight > 1:
                    overlap.append(in_flight)

        def _exit(self):
            nonlocal in_flight
            with guard:
                in_flight -= 1

        def get_outlet_state(self, index):
            self._enter()
            try:
                time.sleep(0.05)
                polled.set()
                return state[index]
            finally:
                self._exit()

        def set_outlet_state(self, index, value):
            self._enter()
            try:
                time.sleep(0.05)
                state[index] = value
                switched.set()
            finally:
                self._exit()

    rclpy.init()
    node = rclpy.create_node(
        'dli_test',
        parameter_overrides=[
            Parameter('address', value='127.0.0.1'),
            Parameter('username', value='admin'),
            Parameter('password', value='secret'),
            Parameter('outlets.0.name', value='starlink'),
            Parameter('outlets.0.outlet', value=1),
        ],
    )
    observer = rclpy.create_node('dli_observer')
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    executor.add_node(observer)

    try:
        with patch('dli_power_switch.dli_power_switch_node.DLIClient', TrackingClient):
            monitor_outlets(node)

        spin_thread = threading.Thread(target=executor.spin, daemon=True)
        spin_thread.start()

        # Startup guard-condition poll completes before late subscriber attaches
        assert polled.wait(timeout=2.0)

        received = []
        got_status = threading.Event()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        observer.create_subscription(
            OutletStatus,
            '/dli_test/outlet/starlink/status',
            lambda msg: (received.append(msg.is_active), got_status.set()),
            latched,
        )
        assert got_status.wait(timeout=2.0)
        assert received[0] is True

        # Trigger control writes concurrently with 1 Hz polling
        pub = observer.create_publisher(Bool, '/dli_test/outlet/starlink/control', 10)
        deadline = time.monotonic() + 2.0
        while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
            time.sleep(0.02)
        pub.publish(Bool(data=False))
        assert switched.wait(timeout=2.0)
        assert overlap == []
    finally:
        executor.shutdown()
        observer.destroy_node()
        node.destroy_node()
        rclpy.try_shutdown()
