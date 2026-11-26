import os
import stat
import subprocess
import tempfile
import textwrap
import unittest
from pathlib import Path

SCRIPT = Path(__file__).resolve().parents[1] / 'scripts' / 'run_ifcb_emulator'


def make_fake_simulator(root: Path) -> Path:
    sim = root / 'ifcb-simulator'
    (sim / 'ifcb_sim').mkdir(parents=True)
    (sim / 'replay' / 'fixture' / 'frames').mkdir(parents=True)
    (sim / 'camera').mkdir(parents=True)
    (sim / 'replay' / 'host.py').write_text('# host\n')
    (sim / 'replay' / 'signalr_client.py').write_text('# signalr\n')
    (sim / 'replay' / 'fixture' / 'Settings.txt').write_text('ImagerID:152\r\n')
    return sim


def write_executable(path: Path, body: str) -> None:
    path.write_text(textwrap.dedent(body))
    path.chmod(path.stat().st_mode | stat.S_IXUSR)


class TestRunIfcbEmulator(unittest.TestCase):
    def make_env(self, bin_dir: Path, tmp_dir: Path, extra=None):
        env = {
            'PATH': f'{bin_dir}:/usr/bin:/bin',
            'HOME': str(tmp_dir / 'home'),
            'TMPDIR': str(tmp_dir / 'tmp'),
        }
        Path(env['HOME']).mkdir(parents=True, exist_ok=True)
        Path(env['TMPDIR']).mkdir(parents=True, exist_ok=True)
        if extra:
            env.update(extra)
        return env

    def test_requires_simulator_dir_or_env(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            env = self.make_env(tmp_path / 'bin', tmp_path)
            res = subprocess.run(
                [str(SCRIPT), '', '--ros-args', '-r', '__node:=ifcb_emulator'],
                env=env,
                capture_output=True,
                text=True,
            )
            self.assertEqual(res.returncode, 2)
            self.assertIn('ifcb_simulator_dir', res.stderr)
            self.assertIn('IFCB_SIMULATOR_DIR', res.stderr)

    def test_rejects_incomplete_simulator_checkout(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            incomplete = tmp_path / 'not-a-sim'
            incomplete.mkdir()
            env = self.make_env(tmp_path / 'bin', tmp_path)
            res = subprocess.run(
                [str(SCRIPT), str(incomplete)],
                env=env,
                capture_output=True,
                text=True,
            )
            self.assertEqual(res.returncode, 2)
            self.assertIn('WHOIGit/ifcb-simulator', res.stderr)

    def test_missing_camera_image_prints_build_hint(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            sim = make_fake_simulator(tmp_path)
            bin_dir = tmp_path / 'bin'
            bin_dir.mkdir()
            write_executable(
                bin_dir / 'docker',
                """\
                #!/bin/sh
                if [ "$1" = "info" ]; then
                    exit 0
                fi
                if [ "$1" = "image" ] && [ "$2" = "inspect" ]; then
                    exit 1
                fi
                exit 1
                """,
            )
            env = self.make_env(bin_dir, tmp_path)
            res = subprocess.run(
                [str(SCRIPT), str(sim)],
                env=env,
                capture_output=True,
                text=True,
            )
            self.assertEqual(res.returncode, 1)
            self.assertIn('docker build -t phyto/aravis-ifcb:local', res.stderr)
            self.assertIn(f'{sim}/camera', res.stderr)

    def test_launches_simulator_containers_and_ros_nodes(self):
        with tempfile.TemporaryDirectory() as tmp:
            tmp_path = Path(tmp)
            home_dir = tmp_path / 'home'
            home_dir.mkdir()
            sim = make_fake_simulator(home_dir)
            bin_dir = tmp_path / 'bin'
            bin_dir.mkdir()
            log_file = tmp_path / 'calls.log'

            write_executable(
                bin_dir / 'docker',
                f"""\
                #!/bin/bash
                printf 'docker %s\\n' "$*" >> "{log_file}"
                case "$1" in
                    info) exit 0 ;;
                    image) exit 0 ;;
                    network) exit 0 ;;
                    run) exit 0 ;;
                    cp)
                        dest="${{3}}"
                        mkdir -p "$dest"
                        printf '[]' > "$dest/runsample.json"
                        exit 0
                        ;;
                    logs)
                        echo 'Feature generation switched OFF.'
                        exit 0
                        ;;
                    inspect)
                        if [[ "$*" == *"State.Running"* ]]; then
                            echo 'true'
                        else
                            echo '172.18.0.3'
                        fi
                        exit 0
                        ;;
                    exec) exit 0 ;;
                    container) exit 0 ;;
                    stop) exit 0 ;;
                    rm) exit 0 ;;
                esac
                exit 0
                """,
            )
            write_executable(
                bin_dir / 'ros2',
                f"""\
                #!/bin/bash
                printf 'ros2 %s\\n' "$*" >> "{log_file}"
                exit 0
                """,
            )

            # Test env-var fallback with ROS 2 empty launch arg and tilde path
            env = self.make_env(
                bin_dir,
                tmp_path,
                extra={'IFCB_SIMULATOR_DIR': '~/ifcb-simulator'},
            )
            res = subprocess.run(
                [str(SCRIPT), '', '--ros-args', '-r', '__node:=ifcb_emulator'],
                env=env,
                capture_output=True,
                text=True,
            )
            self.assertEqual(res.returncode, 0, msg=res.stderr)
            calls = log_file.read_text()
            self.assertIn(f'-v {sim}/replay/fixture/frames:/frames:ro', calls)
            self.assertIn(f'-v {sim}/ifcb_sim:/sim/ifcb_sim:ro', calls)
            self.assertIn(f'-v {sim}/replay:/sim/replay:ro', calls)
            self.assertIn('-e PYTHONPATH=/sim', calls)
            self.assertIn('/sim/replay/host.py --mode simulate --forced-image 1', calls)
            self.assertIn('/sim/replay/signalr_client.py --instrument 111-111-152', calls)
            self.assertIn(
                'ros2 launch phyto_arm ifcb_emulator.launch.py address:=172.18.0.3 serial:=111-111-152',
                calls,
            )
            self.assertIn('docker network rm phyto-ifcb-', calls)
            self.assertFalse((home_dir / 'ifcb-sim').exists())
