"""Exercise post-recording export routing without launching sensor processes."""

import ast
import contextlib
import io
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock


WORKSPACE = Path(__file__).parents[1]
SOURCE = (WORKSPACE / 'script/start_all.sh').read_text().split("<<'PY'\n", 1)[1].rsplit('\nPY', 1)[0]
MODULE = ast.parse(SOURCE)
# Execute the actual export block, bypassing hardware checks and acquisition.
EXPORT_BLOCK = next(
    node for node in MODULE.body
    if isinstance(node, ast.If)
    and any(isinstance(child, ast.Assign)
            and any(isinstance(target, ast.Name) and target.id == 'bag_dir'
                    for target in child.targets)
            for child in node.body)
)
EXPORT_CODE = compile(ast.Module(body=[EXPORT_BLOCK], type_ignores=[]), 'start_all.sh', 'exec')


class StartAllExportTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.session = Path(self.directory.name)
        self.bag_dir = self.session / 'rosbag'
        self.bag_dir.mkdir()
        self.template = WORKSPACE / 'config/ob_gins_vlp_template.yaml'

    def export(self, run):
        namespace = {
            'args': SimpleNamespace(record_bag=True, config_template=self.template),
            'ws': WORKSPACE, 'session': self.session, 'sys': sys, 'result': 0,
            'subprocess': SimpleNamespace(run=run, CalledProcessError=subprocess.CalledProcessError),
        }
        with contextlib.redirect_stdout(io.StringIO()), contextlib.redirect_stderr(io.StringIO()):
            exec(EXPORT_CODE, namespace)
        return namespace['result']

    def test_single_bag_passes_current_imu_and_template_to_vlp(self):
        bag = self.bag_dir / 'bag_0.db3'
        bag.touch()
        run = Mock()
        self.assertEqual(self.export(run), 0)
        self.assertEqual(run.call_count, 2)
        imu_command, vlp_command = [call.args[0] for call in run.call_args_list]
        self.assertEqual(Path(imu_command[1]).name, 'export_rosbag_imu.py')
        self.assertEqual(imu_command[3], str(self.bag_dir / 'imu_body.txt'))
        self.assertEqual(vlp_command[3], str(self.bag_dir / 'vlp_position_rss_1hz.txt'))
        self.assertEqual(vlp_command[vlp_command.index('--imu-file') + 1], imu_command[3])
        self.assertEqual(vlp_command[vlp_command.index('--config-template') + 1], str(self.template))
        self.assertNotIn('--no-config', vlp_command)

    def test_split_bags_reset_success_and_skip_config_after_imu_failure(self):
        bags = [self.bag_dir / f'bag_{i}.db3' for i in range(2)]
        for bag in bags:
            bag.touch()
        # Even a pre-existing IMU text must not be used after this export fails.
        stale = self.bag_dir / 'bag_1' / 'imu_body.txt'
        stale.parent.mkdir()
        stale.write_text('old or partial IMU data\n')

        def run_command(command, **kwargs):
            if command[2] == str(bags[1]) and Path(command[1]).name == 'export_rosbag_imu.py':
                raise subprocess.CalledProcessError(1, command)

        run = Mock(side_effect=run_command)
        self.assertEqual(self.export(run), 1)
        commands = [call.args[0] for call in run.call_args_list]
        self.assertEqual(len(commands), 4)
        self.assertEqual(Path(commands[1][3]).parent, self.bag_dir / 'bag_0')
        self.assertNotIn('--no-config', commands[1])
        self.assertEqual(Path(commands[3][3]).parent, self.bag_dir / 'bag_1')
        self.assertIn('--no-config', commands[3])
        self.assertNotIn('--imu-file', commands[3])

    def test_config_failure_retries_vlp_only_and_reports_failure(self):
        (self.bag_dir / 'bag_0.db3').touch()

        def run_command(command, **kwargs):
            if Path(command[1]).name == 'export_rosbag_vlp.py' and '--no-config' not in command:
                raise subprocess.CalledProcessError(1, command)

        run = Mock(side_effect=run_command)
        self.assertEqual(self.export(run), 1)
        self.assertEqual(run.call_count, 3)
        config_command, retry_command = [call.args[0] for call in run.call_args_list[1:]]
        self.assertEqual(retry_command, config_command + ['--no-config'])

    def test_empty_bag_directory_reports_failure(self):
        run = Mock()
        self.assertEqual(self.export(run), 1)
        run.assert_not_called()


if __name__ == '__main__':
    unittest.main()
