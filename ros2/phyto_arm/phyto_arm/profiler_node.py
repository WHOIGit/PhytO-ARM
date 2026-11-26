#!/usr/bin/env python3
import functools
import itertools
import os
import random
import threading

import numpy as np
import rclpy
import scipy.interpolate
import scipy.signal

from ds_sensor_msgs.msg import DepthPressure
from phyto_arm_msgs.action import MoveToDepth
from phyto_arm_msgs.msg import DepthProfile
from phyto_sim_utils.parameters import declare_number
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from rospy_too_interfaces.msg import ActionEvent


buffer_lock = threading.Lock()
action_stopped_ev = threading.Event()


# Flag indicating whether a move_to_depth action is being performed and hence
# depth messages should be recorded.
is_recording = False

# Lists of accumulated depth and data messages while recording
data_msgs, depth_msgs = [], []

# Data topic Subscriber and associated message field
data_field, data_sub = None, None


def record_data(dest, msg):
    with buffer_lock:
        if is_recording:
            dest.append(msg)


def on_action_start(node, subscribe_data, action_msg):
    global is_recording
    if action_msg.payload_type != 'phyto_arm_msgs/action/MoveToDepth_Goal':
        return

    # Wait a short while to make sure that the 'result' message from the
    # previous goal is processed first.
    #
    # The wait() call will block until the Event object's internal flag is set,
    # or until the timeout occurs. The internal flag is set in the 'result'
    # message handler, so this should block until we get a result.
    action_stopped_ev.wait(timeout=1.0)

    # Now clear the Event's internal flag so that the next time through it
    # blocks again.
    action_stopped_ev.clear()

    with buffer_lock:
        is_recording = False
        start_recording(node, subscribe_data)


def resolve_topic_name(node, topic):
    if topic.startswith('/'):
        return topic
    ns = node.get_namespace()
    if not isinstance(ns, str):
        return topic
    if topic.startswith('~/'):
        return f'{ns.rstrip("/")}/{node.get_name()}/{topic[2:]}'
    return f'{ns.rstrip("/")}/{topic}'


def start_recording(node, subscribe_data):
    global data_field, data_sub, is_recording

    # Clear them
    del data_msgs[:], depth_msgs[:]

    # Subscribe to the desired topic. We do this here so that the operator can
    # update the params between casts.
    data_field = node.get_parameter('data_field').value
    data_topic = node.get_parameter('data_topic').value
    if data_sub is None or data_sub.topic_name != resolve_topic_name(node, data_topic):
        if data_sub is not None:
            node.get_logger().info(f'Unsubscribing from {data_sub.topic_name}')
            node.destroy_subscription(data_sub)
            data_sub = None

        node.get_logger().info(f'Subscribing to {data_topic}')
        subscribe_data(data_topic)

    # Start recording
    is_recording = True


def on_action_stop(node, pub, action_msg):
    global is_recording
    if action_msg.payload_type != 'phyto_arm_msgs/action/MoveToDepth_Result':
        return

    with buffer_lock:
        is_recording = False
        try:
            publish_profile(node, pub, action_msg)
        except (AttributeError, KeyError, ValueError) as err:
            node.get_logger().error(f'Failed to publish profile: {err}')
        finally:
            action_stopped_ev.set()


def publish_profile(node, pub, action_msg):
    msg_class = type(data_msgs[0]) if data_msgs else None

    # Group messages based on header time to correlate them. Assumptions:
    #   1. The configured message topic has a std_msg/Header with timestamp.
    #   2. The timestamps match up exactly (true of AML and RBR messages).
    #   3. The data message is not a DepthPressure message.
    groups = {}
    for m in itertools.chain(depth_msgs, data_msgs):
        groups.setdefault((m.header.stamp.sec, m.header.stamp.nanosec), {})[type(m)] = m

    # Create an array of depth x data, discarding any mismatched pairs
    data = np.array([
        (v[DepthPressure].depth, getattr(v[msg_class], data_field))
        for v in groups.values()
        if len(v) == 2 and \
            v[DepthPressure].depth != DepthPressure.DEPTH_PRESSURE_NO_DATA
    ])

    if len(groups) != data.shape[0]:
        node.get_logger().warning(f'Discarded {len(groups) - data.shape[0]} data points')

    if data.shape[0] < 2:
        node.get_logger().error('Did not receive enough data')
        return

    # Get optional min and max depth params
    min_depth = node.get_parameter_or('peak_min_depth', Parameter('peak_min_depth')).value
    max_depth = node.get_parameter_or('peak_max_depth', Parameter('peak_max_depth')).value

    # Filter out data points outside the specified depth range
    if min_depth is not None and max_depth is not None:
        len_before = data.shape[0]
        data = data[(data[:,0] >= min_depth) & (data[:,0] <= max_depth)]
        node.get_logger().info(f'Profile depths filtered: {min_depth} to {max_depth} m. '
                      f'{data.shape[0]}/{len_before} points remain')

    # Create a function that linearly interpolates between points
    f = scipy.interpolate.interp1d(data[:,0], data[:,1])

    # Sample the interpolated function at a regular interval
    res = node.get_parameter('resolution').value
    x = np.arange(data[:,0].min(), data[:,0].max(), res)
    y = f(x)

    # TODO: Noise elimination, smoothing, etc.

    # Publish the resampled profile data
    profile = DepthProfile()
    profile.header.stamp = action_msg.header.stamp
    profile.goal_uuid = deserialize_message(bytes(action_msg.payload), MoveToDepth.Result).uuid
    profile.data_topic = data_sub.topic_name
    profile.data_field = data_field
    profile.depths = x.tolist()
    profile.values = y.tolist()

    pub['all'].publish(profile)
    pub['down' if data[0,0] < data[-1,0] else 'up'].publish(profile)


def configure_node(node: Node) -> None:
    node.declare_parameters('', [
        ('ctd_topic', Parameter.Type.STRING),
        ('data_field', Parameter.Type.STRING),
        ('data_topic', Parameter.Type.STRING),
    ])

    for name in ('peak_max_depth', 'peak_min_depth', 'resolution'):
        declare_number(node, name)

    # Publish DepthProfile messages
    pub = {
        'all':  node.create_publisher(DepthProfile, '~', 1),
        'down': node.create_publisher(DepthProfile, '~/downcast', 1),
        'up':   node.create_publisher(DepthProfile, '~/upcast', 1),
    }

    # Discover sensor publishers as they appear and match their offered QoS.
    def subscribe(topic, dest, msg_type=None):
        publishers = node.get_publishers_info_by_topic(topic)
        if not publishers:
            return None
        qos = QoSProfile(depth=10)
        if all(p.qos_profile.durability == DurabilityPolicy.TRANSIENT_LOCAL for p in publishers):
            qos.durability = DurabilityPolicy.TRANSIENT_LOCAL
        if any(p.qos_profile.reliability == ReliabilityPolicy.BEST_EFFORT for p in publishers):
            qos.reliability = ReliabilityPolicy.BEST_EFFORT
        return node.create_subscription(
            msg_type or get_message(publishers[0].topic_type), topic,
            functools.partial(record_data, dest), qos, callback_group=MutuallyExclusiveCallbackGroup())

    depth_topic = node.get_parameter('ctd_topic').value
    depth_sub = data_topic = None

    def discover():
        nonlocal depth_sub
        global data_sub
        try:
            if depth_sub is None:
                depth_sub = subscribe(depth_topic, depth_msgs, DepthPressure)
            if data_topic is not None and data_sub is None:
                data_sub = subscribe(data_topic, data_msgs)
        except Exception as err:
            node.get_logger().error(f'Failed to subscribe to profile data: {err}')
            timer.cancel()
            return
        if depth_sub is not None and (data_topic is None or data_sub is not None):
            timer.cancel()

    def subscribe_data(topic):
        nonlocal data_topic
        data_topic = topic
        timer.reset()
        discover()

    starts = MutuallyExclusiveCallbackGroup()
    timer = node.create_timer(0.1, discover, callback_group=starts)
    discover()

    # A result must be able to wake the next goal's waiting callback.
    node.create_subscription(ActionEvent, 'winch/move_to_depth/goal',
        functools.partial(on_action_start, node, subscribe_data), 10, callback_group=starts)
    node.create_subscription(ActionEvent, 'winch/move_to_depth/result',
        functools.partial(on_action_stop, node, pub), 10, callback_group=MutuallyExclusiveCallbackGroup())


def main():
    rclpy.init()
    node = rclpy.create_node(f'profiler_{os.getpid()}_{random.getrandbits(32):08x}')
    executor = MultiThreadedExecutor()
    try:
        configure_node(node)
        rclpy.spin(node, executor=executor)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
