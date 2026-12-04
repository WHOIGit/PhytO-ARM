from unittest.mock import Mock

from dli_power_switch.dli_power_switch_node import control_outlet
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
