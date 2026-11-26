from threading import Event
from unittest.mock import Mock

import pytest

from ds_sensor_msgs.msg import Ctd, DepthPressure
from phyto_arm import profiler_node as profiler
from phyto_arm_msgs.msg import MoveToDepthFinished
from rclpy.exceptions import ParameterUninitializedException
from rclpy.parameter import Parameter


def test_bad_field_drops_one_cast(monkeypatch):
    node = Mock()
    settings = {'data_field': 'missing', 'data_topic': '/ctd', 'resolution': 0.5}
    node.get_parameter.side_effect = lambda name: Mock(value=settings[name])
    node.get_parameter_or.side_effect = lambda name, default=None: (
        Mock(value=settings[name]) if name in settings else (default or Parameter(name))
    )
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
        profiler.on_action_start(node, Mock(), None)
        for i in (1, 2):
            depth = DepthPressure(depth=float(i))
            data = Ctd(temperature=float(i))
            depth.header.stamp.sec = data.header.stamp.sec = i
            profiler.record_data(profiler.depth_msgs, depth)
            profiler.record_data(profiler.data_msgs, data)
        profiler.on_action_stop(node, pub, MoveToDepthFinished())
        assert profiler.action_stopped_ev.is_set()
        if field == 'missing':
            node.get_logger().error.assert_called_once()
            pub['all'].publish.assert_not_called()

    profile, = pub['all'].publish.call_args.args
    assert profile.data_field == 'temperature'
    assert list(profile.values) == [1.0, 1.5]


def test_parameter_exception_bubbles_out_of_on_action_stop(monkeypatch):
    node = Mock()
    node.get_parameter.side_effect = ParameterUninitializedException('resolution')
    node.get_parameter_or.side_effect = lambda name, default=None: default or Parameter(name)
    pub = {name: Mock() for name in ('all', 'down', 'up')}
    monkeypatch.setattr(profiler, 'data_sub', Mock(topic_name='/ctd'))
    monkeypatch.setattr(profiler, 'data_msgs', [])
    monkeypatch.setattr(profiler, 'depth_msgs', [])
    monkeypatch.setattr(profiler, 'data_field', 'temperature')
    monkeypatch.setattr(profiler, 'is_recording', True)
    monkeypatch.setattr(profiler, 'action_stopped_ev', Event())

    for i in (1, 2):
        depth = DepthPressure(depth=float(i))
        data = Ctd(temperature=float(i))
        depth.header.stamp.sec = data.header.stamp.sec = i
        profiler.record_data(profiler.depth_msgs, depth)
        profiler.record_data(profiler.data_msgs, data)

    with pytest.raises(ParameterUninitializedException):
        profiler.on_action_stop(node, pub, MoveToDepthFinished())
    assert profiler.action_stopped_ev.is_set()


def test_relative_data_topic_does_not_resubscribe(monkeypatch):
    node = Mock()
    node.get_namespace.return_value = '/arm_ifcb'
    node.get_name.return_value = 'profiler'
    settings = {'data_field': 'temperature', 'data_topic': 'ctd/ctd'}
    node.get_parameter.side_effect = lambda name: Mock(value=settings[name])
    sub = Mock(topic_name='/arm_ifcb/ctd/ctd')
    subscribe_data = Mock()
    monkeypatch.setattr(profiler, 'data_sub', sub)
    monkeypatch.setattr(profiler, 'data_msgs', [])
    monkeypatch.setattr(profiler, 'depth_msgs', [])
    monkeypatch.setattr(profiler, 'data_field', None)
    monkeypatch.setattr(profiler, 'is_recording', False)

    profiler.start_recording(node, subscribe_data)
    node.destroy_subscription.assert_not_called()
    subscribe_data.assert_not_called()

    settings['data_topic'] = 'ctd/aml/port3/chloroblue'
    profiler.start_recording(node, subscribe_data)
    node.destroy_subscription.assert_called_once_with(sub)
    subscribe_data.assert_called_once_with('ctd/aml/port3/chloroblue')
