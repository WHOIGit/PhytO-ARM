import importlib.machinery
import importlib.util
import os
import re
import signal
import subprocess
import sys
import tempfile
import textwrap
import unittest
from pathlib import Path

import yaml


REPO_ROOT = Path(__file__).resolve().parents[3]


def load_deployment_module():
    try:
        from phyto_arm import deployment
        return deployment
    except ImportError:
        script = REPO_ROOT / 'phyto-arm'
        loader = importlib.machinery.SourceFileLoader('phyto_arm_deployment', str(script))
        spec = importlib.util.spec_from_loader(loader.name, loader)
        module = importlib.util.module_from_spec(spec)
        loader.exec_module(module)
        return module


def assert_valid_ros2_params(tc, obj, path=''):
    """Recursively verify no None values or empty dicts appear in a params dict."""
    tc.assertIsNotNone(obj, f'Unexpected None at {path}')
    if isinstance(obj, dict):
        tc.assertTrue(len(obj) > 0, f'Unexpected empty dict at {path}')
        for k, v in obj.items():
            assert_valid_ros2_params(tc, v, f'{path}.{k}' if path else k)
    elif isinstance(obj, list):
        for i, item in enumerate(obj):
            assert_valid_ros2_params(tc, item, f'{path}[{i}]')


class TestDeploymentParams(unittest.TestCase):
    def setUp(self):
        self.deployment = load_deployment_module()

    def test_example_yaml_produces_valid_params_without_wildcard(self):
        example = REPO_ROOT / 'configs' / 'example.yaml'
        if not example.exists():
            self.skipTest('example.yaml not available in install-only test layout')
        config = yaml.safe_load(example.read_text())
        for launch_name in ('main', 'arm_ifcb', 'arm_chanos', 'simulator'):
            params = self.deployment.convert_to_ros2_params(config, launch_name)
            self.assertNotIn('/**', params)
            assert_valid_ros2_params(self, params)

    def test_strips_none_empty_dicts_and_handles_empty_lists(self):
        config = {
            'launch_args': None,
            'alerts': None,
            'arm_ifcb': {
                'profiler': {'peak_min_depth': None, 'resolution': 0.1},
                'ifcb_maintenance': {'bead_interval': None},
                'tasks': {
                    'wiz_probe': {'times': [], 'default_depth': None},
                    'empty_block': {},
                    'pause_tasks_until_connected': False,
                },
            },
            'arm_chanos': {
                'ctd': {'channels': []},
                'tasks': {
                    'default_steps': None,
                    'profiler_peak': {'offset_steps': [], 'enabled': False},
                },
            },
            'seatrac_starlink_manager': {'scheduled_on': None, 'shutdown_reminder': 300},
            'web': {'field_map': {'empty_list': {'default': []}}},
        }
        params = self.deployment.convert_to_ros2_params(config, 'arm_ifcb')
        assert_valid_ros2_params(self, params)
        self.assertNotIn('/**', params)
        self.assertNotIn('/arm_ifcb/ifcb_runner', params)
        self.assertNotIn('/arm_chanos/ctd', params)
        self.assertNotIn('peak_min_depth', params['/arm_ifcb/profiler']['ros__parameters'])
        self.assertNotIn('scheduled_on', params['/seatrac_starlink_manager']['ros__parameters'])
        self.assertEqual(params['/web']['ros__parameters']['field_map.empty_list.default'], [])
        self.assertEqual(
            params['/arm_ifcb/arm']['ros__parameters']['tasks'],
            {'pause_tasks_until_connected': False},
        )
        self.assertEqual(
            params['/arm_chanos/arm']['ros__parameters']['tasks'],
            {'profiler_peak': {'enabled': False}},
        )

    def test_prep_ros2_launch_handles_null_launch_args(self):
        args = type('Args', (), {'config': '/tmp/site.yaml'})()
        cmd, _ = self.deployment.prep_ros2_launch(
            args, {'launch_args': None}, {}, 'phyto_arm', 'main.launch.py'
        )
        self.assertNotIn('None', ' '.join(cmd))
        cmd2, _ = self.deployment.prep_ros2_launch(
            args, {'launch_args': {'ifcb_winch': True, 'unused': None}}, {}, 'phyto_arm', 'arm_ifcb.launch.py'
        )
        self.assertIn('ifcb_winch:=True', cmd2)
        self.assertFalse(any('unused' in item for item in cmd2))

    def test_rosbag_exclude_regex_excludes_parameter_events(self):
        rosbag_launch = REPO_ROOT / 'src' / 'phyto_arm' / 'launch' / 'rosbag.launch.py'
        if not rosbag_launch.exists():
            self.skipTest('rosbag.launch.py not available in install-only test layout')
        src = rosbag_launch.read_text()
        self.assertIn('/parameter_events', src)
        # Extract the concatenated regex string inside '--exclude'
        m = re.search(r"'--exclude',\s*((?:\s*(?:#[^\n]*\n\s*)?'[^']*')+)", src)
        self.assertIsNotNone(m)
        pattern = ''.join(re.findall(r"'([^']*)'", m.group(1)))
        self.assertIsNotNone(re.search(pattern, '/parameter_events'))
        self.assertIsNotNone(re.search(pattern, '/ifcb/in'))
        self.assertIsNone(re.search(pattern, '/ifcb/in/filtered'))
        self.assertIsNone(re.search(pattern, '/arm_ifcb/winch/move_to_depth/_action/feedback'))
        self.assertIsNone(re.search(pattern, '/arm_ifcb/winch/move_to_depth/_action/status'))


class TestDeploymentProcessControl(unittest.TestCase):
    def run_phyto_arm(self, fake_ros2_body, send_sigterm=False):
        script = REPO_ROOT / 'phyto-arm'
        if not script.exists():
            self.skipTest('phyto-arm script not available in source layout')
        with tempfile.TemporaryDirectory() as tmp:
            t = Path(tmp)
            bin_dir = t / 'bin'
            bin_dir.mkdir()
            log_file = t / 'events.log'
            fake_ros2 = bin_dir / 'ros2'
            fake_ros2.write_text(textwrap.dedent(fake_ros2_body).format(log=log_file))
            fake_ros2.chmod(0o755)
            cfg = t / 'site.yaml'
            cfg.write_text('name: test\n')

            # Invoke start() directly without requiring ament_index_python
            runner = textwrap.dedent(f"""\
                import importlib.machinery, importlib.util, sys
                loader = importlib.machinery.SourceFileLoader('dep', {str(script)!r})
                spec = importlib.util.spec_from_loader(loader.name, loader)
                mod = importlib.util.module_from_spec(spec)
                loader.exec_module(mod)
                args = type('Args', (), {{'launch_name': 'main', 'config': {str(cfg)!r}, 'skip_validation': True}})()
                sys.exit(mod.start(args))
            """)
            env = {**os.environ, 'PATH': f'{bin_dir}:{os.environ.get("PATH", "")}'}
            proc = subprocess.Popen(
                [sys.executable, '-c', runner],
                env=env,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
            )
            if send_sigterm:
                # Wait until both fake ros2 processes have started
                for _ in range(50):
                    if log_file.exists() and len(log_file.read_text().splitlines()) >= 2:
                        break
                    subprocess.run(['sleep', '0.05'])
                proc.send_signal(signal.SIGTERM)
            stdout, stderr = proc.communicate(timeout=10)
            events = log_file.read_text().splitlines() if log_file.exists() else []
            return proc.returncode, stdout, stderr, events

    def test_sigterm_stops_nodes_before_rosbag_and_exits_zero(self):
        fake_ros2 = """\
            #!/bin/bash
            role=nodes
            [[ "$*" == *rosbag.launch.py* ]] && role=rosbag
            echo "start:$role" >> "{log}"
            trap 'echo "sigint:$role" >> "{log}"; exit 0' INT
            while true; do sleep 0.1; done
        """
        rc, _, stderr, events = self.run_phyto_arm(fake_ros2, send_sigterm=True)
        self.assertEqual(rc, 0, msg=stderr)
        self.assertIn('sigint:nodes', events)
        self.assertIn('sigint:rosbag', events)
        self.assertLess(events.index('sigint:nodes'), events.index('sigint:rosbag'))

    def test_unexpected_child_exit_returns_nonzero_and_flushes_rosbag(self):
        fake_ros2 = """\
            #!/bin/bash
            if [[ "$*" == *rosbag.launch.py* ]]; then
                echo "start:rosbag" >> "{log}"
                trap 'echo "sigint:rosbag" >> "{log}"; exit 0' INT
                while true; do sleep 0.1; done
            else
                echo "start:nodes" >> "{log}"
                sleep 0.1
                exit 0
            fi
        """
        rc, _, stderr, events = self.run_phyto_arm(fake_ros2, send_sigterm=False)
        self.assertNotEqual(rc, 0, msg=stderr)
        self.assertIn('sigint:rosbag', events)
