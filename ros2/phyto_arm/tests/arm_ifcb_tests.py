import unittest

from datetime import datetime
from unittest.mock import Mock, patch

from phyto_arm import arm_ifcb
from rclpy.parameter import Parameter
from rclpy.time import Time


class TestWizToRosTime(unittest.TestCase):
    @patch('phyto_arm.arm_ifcb.datetime', wraps=datetime)
    def test_wiz_to_rostime_next_day(self, mock_datetime):
        # Mock datetime.now() to return a specific point in time in the evening
        mock_now = datetime(2024, 2, 16, 23, 0)  # Feb 16, 2024, 11:00 PM
        mock_datetime.now.return_value = mock_now

        # Calculate the expected ROS time for the next day
        target_time = datetime(2024, 2, 17, 9, 0)  # Target time: Feb 17, 2024, 9:00 AM
        expected_secs_since_epoch = target_time.timestamp()
        expected_ros_time = Time(seconds=expected_secs_since_epoch)

        # Call the function under test and get the return value
        result_ros_time = arm_ifcb.wiz_to_rostime("09:00")

        # Verify that the result matches the expected ROS time for the next day
        self.assertEqual(result_ros_time.nanoseconds, expected_ros_time.nanoseconds, "The returned ROS time does not match the expected time for the next day.")


    @patch('phyto_arm.arm_ifcb.datetime', wraps=datetime)
    def test_wiz_to_rostime_before_current_time(self, mock_datetime):
        # Mock datetime.now() to return a specific point in time
        mock_now = datetime(2024, 2, 16, 10, 30)  # Feb 16, 2024, 10:30 AM
        mock_datetime.now.return_value = mock_now

        # Calculate the expected ROS time for the same day but later
        target_time = datetime(2024, 2, 16, 10, 0)  # Target time: 10:00 AM same day
        expected_secs_since_epoch = target_time.timestamp() + 86400  # Adding one day since 10:00 AM has already passed
        expected_ros_time = Time(seconds=expected_secs_since_epoch)

        # Call the function under test with a time before the current mock time to ensure it rolls over to the next day
        result_ros_time = arm_ifcb.wiz_to_rostime("10:00")

        # Verify that the result matches the expected ROS time for the next day due to time rollover
        self.assertEqual(result_ros_time.nanoseconds, expected_ros_time.nanoseconds, "The returned ROS time should roll over to the next day when the target time is before the current time.")

# TODO: Finish this test case. Mocking datetime.now() causes this particular
# function to break as it tries to compare instances of MagicMock.
# class TestFindNextWizTime(unittest.TestCase):
#     @patch('phyto_arm.arm_ifcb.arm')
#     def test_find_next_wiz_time(self, mock_arm):
#         mock_arm.node.get_parameter.return_value = Parameter('value', value=["12:00", "15:00", "18:00"])
#         # Now is 14:00
#         mock_now = datetime(2024, 2, 16, 14, 0)
#         # Next wiz time should be 15:00
#         expected = datetime(2024, 2, 16, 15, 0).timestamp()
#         with patch('phyto_arm.arm_ifcb.datetime', wraps=datetime) as mock_datetime:
#             mock_datetime.now.return_value = mock_now
#             next_time = arm_ifcb.find_next_wiz_time()
#             self.assertEqual(next_time.nanoseconds / 1e9, expected, "The next wiz time is not correct.")


class TestItsWizTime(unittest.TestCase):
    @patch('phyto_arm.arm_ifcb.arm')
    def test_its_wiz_time_true(self, mock_arm):
        mock_arm.node.get_parameter.return_value = Parameter('value', value=10)  # Preparation window in minutes
        with patch('phyto_arm.arm_ifcb.find_next_wiz_time') as mock_find_next_wiz_time:
            mock_find_next_wiz_time.return_value = Time(seconds=datetime(2024, 2, 16, 12, 10).timestamp())
            mock_arm.node.get_clock.return_value.now.return_value = Time(seconds=datetime(2024, 2, 16, 12, 0).timestamp())
            self.assertTrue(arm_ifcb.its_wiz_time(), "It should be wiz time.")


    @patch('phyto_arm.arm_ifcb.arm')
    def test_its_wiz_time_false(self, mock_arm):
        mock_arm.node.get_parameter.return_value = Parameter('value', value=5)  # Preparation window in minutes
        with patch('phyto_arm.arm_ifcb.find_next_wiz_time') as mock_find_next_wiz_time:
            mock_find_next_wiz_time.return_value = Time(seconds=datetime(2024, 2, 16, 12, 10).timestamp())
            mock_arm.node.get_clock.return_value.now.return_value = Time(seconds=datetime(2024, 2, 16, 12, 0).timestamp())
            self.assertFalse(arm_ifcb.its_wiz_time(), "It should not be wiz time yet.")

class TestComputeWizDepth(unittest.TestCase):
    @patch('phyto_arm.arm_ifcb.arm')
    def test_use_profiler_peak_disabled(self, mock_arm):
        mock_arm.node.get_parameter.return_value = Parameter('value', value=False)  # Disable use_profiler_peak
        default_depth = 100  # Set a default depth for when profiler_peak usage is disabled
        mock_arm.node.get_parameter.return_value = Parameter('value', value=default_depth)
        result = arm_ifcb.compute_wiz_depth(50)  # The input value shouldn't matter in this case
        self.assertEqual(result, default_depth, "Should return default depth when use_profiler_peak is disabled.")

    @patch('phyto_arm.arm_ifcb.arm')
    def test_no_profiler_peak_depth_available(self, mock_arm):
        mock_arm.node.get_parameter.side_effect = [Parameter('value', value=v) for v in [200, True, 200, 250, 10]]  # Enable use_profiler_peak, set default depth to 200
        result = arm_ifcb.compute_wiz_depth(None)  # No peak depth available
        self.assertEqual(result, 200, "Should return default depth when no profiler peak depth is available.")

    @patch('phyto_arm.arm_ifcb.arm')
    def test_preferred_depth_within_winch_range(self, mock_arm):
        mock_arm.node.get_parameter.side_effect = lambda name: Parameter(name, value={
            'tasks.wiz_probe.use_profiler_peak': True,
            'tasks.wiz_probe.peak_offset': 10,
            'winch.range.max': 300,
            'winch.range.min': 100,
            'tasks.wiz_probe.default_depth': 200
        }[name])
        peak_depth = 150
        expected_depth = 160  # peak_depth + offset
        result = arm_ifcb.compute_wiz_depth(peak_depth)
        self.assertEqual(result, expected_depth, "Should return preferred depth within winch range.")

    @patch('phyto_arm.arm_ifcb.arm')
    def test_preferred_depth_exceeds_max_depth(self, mock_arm):
        mock_arm.node.get_parameter.side_effect = lambda name: Parameter(name, value={
            'tasks.wiz_probe.use_profiler_peak': True,
            'tasks.wiz_probe.peak_offset': 50,
            'winch.range.max': 200,
            'winch.range.min': 50,
            'tasks.wiz_probe.default_depth': 150
        }[name])
        peak_depth = 160
        expected_depth = 200  # Max depth
        result = arm_ifcb.compute_wiz_depth(peak_depth)
        self.assertEqual(result, expected_depth, "Should return max depth if preferred depth exceeds max depth.")

    @patch('phyto_arm.arm_ifcb.arm')
    def test_preferred_depth_below_min_depth(self, mock_arm):
        mock_arm.node.get_parameter.side_effect = lambda name: Parameter(name, value={
            'tasks.wiz_probe.use_profiler_peak': True,
            'tasks.wiz_probe.peak_offset': -20,
            'winch.range.max': 250,
            'winch.range.min': 100,
            'tasks.wiz_probe.default_depth': 150
        }[name])
        peak_depth = 110
        expected_depth = 100  # Min depth
        result = arm_ifcb.compute_wiz_depth(peak_depth)
        self.assertEqual(result, expected_depth, "Should return min depth if preferred depth is below min depth.")


class TestAwaitWizProbe(unittest.TestCase):
    @patch('phyto_arm.arm_ifcb.arm')
    def test_await_wiz_probe(self, mock_arm):
        mock_arm.node.get_parameter.side_effect = [Parameter('value', value=v) for v in [10, 20]]  # Preparation window in minutes, duration in minutes
        mock_arm.stopping.wait.return_value = False
        with patch('phyto_arm.arm_ifcb.find_next_wiz_time') as mock_find_next_wiz_time:

            mock_callback = Mock()
            # Next wiz time is 12:10
            mock_find_next_wiz_time.return_value = Time(seconds=datetime(2024, 2, 16, 12, 10).timestamp())
            # Now is 12:05
            mock_arm.node.get_clock.return_value.now.return_value = Time(seconds=datetime(2024, 2, 16, 12, 5).timestamp())
            arm_ifcb.await_wiz_probe(mock_callback)
            # Sleep for 5 minute remaining window + 20 minute duration
            mock_arm.stopping.wait.assert_called_once_with(5 * 60 + 20 * 60)  # 2 minutes for wiz duration
            mock_callback.assert_called_once()


class TestItsScheduledDepthTime(unittest.TestCase):
    @patch('phyto_arm.arm_ifcb.arm')
    def test_its_scheduled_depth_time_disabled(self, mock_arm):
        mock_arm.node.get_parameter.return_value = Parameter('value', value=0)  # Scheduled interval set to 0 to disable
        self.assertFalse(arm_ifcb.its_scheduled_depth_time(None), "Scheduled depth should not run when disabled.")


    @patch('phyto_arm.arm_ifcb.arm')
    def test_its_scheduled_depth_time_first_run(self, mock_arm):
        mock_arm.node.get_parameter.return_value = Parameter('value', value=10)  # Interval in minutes
        mock_arm.last_scheduled_time = None
        self.assertTrue(arm_ifcb.its_scheduled_depth_time(None), "Scheduled depth should run on the first attempt.")


    @patch('phyto_arm.arm_ifcb.arm')
    def test_its_scheduled_depth_time_interval_passed(self, mock_arm):
        mock_arm.node.get_parameter.return_value = Parameter('value', value=10)  # Interval in minutes
        mock_arm.last_scheduled_time = Time(seconds=0)  # Simulate an old timestamp
        mock_arm.node.get_clock.return_value.now.return_value = Time(seconds=601)
        self.assertTrue(arm_ifcb.its_scheduled_depth_time(None), "Scheduled depth should run when the interval has passed.")


    @patch('phyto_arm.arm_ifcb.arm')
    def test_its_scheduled_depth_time_peak_below_threshold(self, mock_arm):
        mock_arm.node.get_parameter.side_effect = [Parameter('value', value=v) for v in [10, 0.5]]  # Interval in minutes and peak value threshold
        mock_arm.last_scheduled_time = Time(seconds=100)
        mock_arm.node.get_clock.return_value.now.return_value = Time(seconds=200)
        self.assertTrue(arm_ifcb.its_scheduled_depth_time(0.1), "Scheduled depth should run when peak value is below threshold.")


# TODO: Figure out why get_param mocking seems to break here
# class TestScheduledDepth(unittest.TestCase):
#     @patch('phyto_arm.arm_ifcb.arm')
#     def test_scheduled_depth(self, mock_arm):
#         mock_arm.node.get_parameter.side_effect = [Parameter('value', value=v) for v in [10, 20, 5]]  # Range first, last, count
#         mock_arm.next_scheduled_index = 0
#         target_depth = arm_ifcb.scheduled_depth()
#         self.assertEqual(target_depth, 10.0, "The first scheduled depth should be the first element in the range.")
#         self.assertEqual(mock_arm.next_scheduled_index, 1, "The next scheduled index should increment.")

#         mock_arm.next_scheduled_index = 4
#         target_depth = arm_ifcb.scheduled_depth()
#         self.assertEqual(target_depth, 20.0, "The scheduled depth should wrap around to the start of the range.")

#         mock_arm.next_scheduled_index = 5
#         target_depth = arm_ifcb.scheduled_depth()
#         self.assertEqual(target_depth, 10.0, "The scheduled depth should loop back to the first element after reaching the end of the range.")

#         # Ensure last_scheduled_time is updated correctly
#         mock_arm.node.get_clock.return_value.now.return_value = Time(seconds=1000)
#         arm_ifcb.scheduled_depth()
#         self.assertEqual(mock_arm.last_scheduled_time.nanoseconds / 1e9, 1000, "The last scheduled time should be updated to the current time.")


class TestSendIfcbActionShutdown(unittest.TestCase):
    @patch('phyto_arm.arm_ifcb.ifcb_runner')
    @patch('phyto_arm.arm_ifcb.arm')
    def test_unblocks_on_stopping_while_waiting_for_goal(self, mock_arm, mock_runner):
        from threading import Event, Thread
        stopping = Event()
        mock_arm.stopping = stopping
        pending_goal = Mock()
        mock_runner.send_goal_async.return_value = pending_goal

        worker = Thread(target=arm_ifcb.send_ifcb_action)
        worker.start()
        stopping.set()
        worker.join(timeout=2.0)
        self.assertFalse(worker.is_alive())

    @patch('phyto_arm.arm_ifcb.ifcb_runner')
    @patch('phyto_arm.arm_ifcb.arm')
    def test_unblocks_on_stopping_while_waiting_for_result(self, mock_arm, mock_runner):
        from threading import Event, Thread
        stopping = Event()
        mock_arm.stopping = stopping

        goal_future = Mock()
        handle = Mock(accepted=True)
        result_future = Mock()
        handle.get_result_async.return_value = result_future
        goal_future.result.return_value = handle
        goal_future.add_done_callback.side_effect = lambda cb: cb(goal_future)
        mock_runner.send_goal_async.return_value = goal_future

        worker = Thread(target=arm_ifcb.send_ifcb_action)
        worker.start()
        stopping.set()
        worker.join(timeout=2.0)
        self.assertFalse(worker.is_alive())
        handle.get_result_async.assert_called_once()
