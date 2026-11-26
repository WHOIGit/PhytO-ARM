from threading import Event
from unittest.mock import Mock

from ds_sensor_msgs.msg import Ctd, DepthPressure
from phyto_arm import profiler_node as profiler
from phyto_arm_msgs.action import MoveToDepth
from rclpy.serialization import serialize_message
from rospy_too_interfaces.msg import ActionEvent


def test_bad_field_drops_one_cast(monkeypatch):
    node = Mock()
    settings = {'data_field': 'missing', 'data_topic': '/ctd', 'resolution': 0.5}
    node.get_parameter.side_effect = lambda name: Mock(value=settings.get(name))
    pub = {name: Mock() for name in ('all', 'down', 'up')}
    monkeypatch.setattr(profiler, 'data_sub', Mock(topic_name='/ctd'))
    monkeypatch.setattr(profiler, 'data_msgs', [])
    monkeypatch.setattr(profiler, 'depth_msgs', [])
    monkeypatch.setattr(profiler, 'data_field', None)
    monkeypatch.setattr(profiler, 'is_recording', False)
    monkeypatch.setattr(profiler, 'action_stopped_ev', Event())
    profiler.action_stopped_ev.set()

    for field in ('missing', 'temperature'):
        settings['data_field'] = field
        profiler.on_action_start(node, Mock(), ActionEvent(payload_type='phyto_arm_msgs/action/MoveToDepth_Goal'))
        for i in (1, 2):
            depth = DepthPressure(depth=float(i))
            data = Ctd(temperature=float(i))
            depth.header.stamp.sec = data.header.stamp.sec = i
            profiler.record_data(profiler.depth_msgs, depth)
            profiler.record_data(profiler.data_msgs, data)
        profiler.on_action_stop(node, pub, ActionEvent(payload_type='phyto_arm_msgs/action/MoveToDepth_Result', payload=serialize_message(MoveToDepth.Result())))
        assert profiler.action_stopped_ev.is_set()
        if field == 'missing':
            node.get_logger().error.assert_called_once()
            pub['all'].publish.assert_not_called()

    profile, = pub['all'].publish.call_args.args
    assert profile.data_field == 'temperature'
    assert list(profile.values) == [1.0, 1.5]
