"""在临时目录验证同步编译流程，不连接山猫。"""
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[2]


class SyncRobotTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.addCleanup(self.tmp.cleanup)
        self.base = Path(self.tmp.name)
        self.deploy = self.base / 'workspace/robot-deep_robotics-lynx_s10/outdoor'
        (self.deploy / 'scripts').mkdir(parents=True)
        (self.deploy / 'run').mkdir()
        (self.deploy / 'scripts/environment.sh').write_text(
            (ROOT / 'robot-deep_robotics-lynx_s10/outdoor/scripts/environment.sh').read_text())
        self.bin = self.base / 'bin'
        self.bin.mkdir()
        (self.base / 'workspace/robonix').mkdir()
        (self.base / 'workspace/tools').mkdir()
        (self.base / 'workspace/tools/robot_source_hash.py').write_text(
            (ROOT / 'tools/robot_source_hash.py').read_text())
        (self.deploy / '.venv/bin').mkdir(parents=True)
        import sys
        (self.deploy / '.venv/bin/python').symlink_to(sys.executable)
        setup = self.base / 'setup.bash'
        setup.write_text(':\n')
        (self.base / 'install').mkdir()
        (self.base / 'install/setup.bash').write_text(':\n')
        self.log = self.base / 'calls.jsonl'
        self.env = dict(os.environ, PATH=f'{self.bin}:{os.environ["PATH"]}',
                        ROS_SETUP=str(setup), DRDDS_SETUP=str(setup),
                        RSLIDAR_WS=str(self.base), TEST_DEPLOY=str(self.deploy),
                        TEST_LOG=str(self.log))
        # 不执行 rsync；把远程 Bash 交给临时目录中的真实环境脚本执行。
        mock = '''#!/usr/bin/env python3
import json, os, pathlib, subprocess, sys
name = pathlib.Path(sys.argv[0]).name
with open(os.environ['TEST_LOG'], 'a') as f:
    f.write(json.dumps([name, sys.argv[1:], os.environ.get('SCENE_WEB_PORT')]) + '\\n')
if name == 'ssh':
    if 'bash -s --' in sys.argv[-1]:
        import shlex
        args = shlex.split(sys.argv[-1])
        args[3] = os.environ['TEST_DEPLOY']
        sys.exit(subprocess.call(args))
    sys.exit(int(os.environ.get('TEST_LOCK_FAIL', '0')))
if name == 'rbnx':
    sys.exit(int(os.environ.get('TEST_BUILD_FAIL', '0')))
if name == 'cargo':
    target = pathlib.Path('target/debug')
    target.mkdir(parents=True, exist_ok=True)
    for tool in ('rbnx', 'robonix-codegen', 'robonix-atlas', 'robonix-soma'):
        (target / tool).write_text(pathlib.Path(sys.argv[0]).read_text())
'''
        for name in ('ssh', 'rsync', 'rbnx', 'cargo'):
            p = self.bin / name
            p.write_text(mock)
            p.chmod(0o755)
        (self.deploy / 'bin').mkdir()
        (self.deploy / 'bin/rbnx').symlink_to(self.bin / 'rbnx')
        (self.deploy / 'bin/cargo').symlink_to(self.bin / 'cargo')

    def run_sync(self, *args):
        return subprocess.run(['bash', str(ROOT / 'tools/sync_robot.sh'), *args],
                              env=self.env, capture_output=True, text=True)

    def calls(self):
        return [json.loads(line) for line in self.log.read_text().splitlines()] if self.log.exists() else []

    def test_sync_build_and_persist_port(self):
        cache = self.deploy / 'rbnx-build/cache'
        cache.parent.mkdir()
        cache.write_text('keep')
        (self.deploy / 'packages').mkdir()
        (self.deploy / 'framework').mkdir()
        result = self.run_sync('--scene-port', '50120')
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual((self.deploy / 'run/scene.port').read_text(), '50120\n')
        self.assertEqual(cache.read_text(), 'keep')
        calls = self.calls()
        self.assertEqual(len([c for c in calls if c[0] == 'rsync']), 2)
        self.assertFalse((self.deploy / 'packages').exists())
        self.assertFalse((self.deploy / 'framework').exists())
        build = next(c for c in calls if c[0] == 'rbnx')
        self.assertEqual(build[1], ['build', '-f', 'robonix_manifest.yaml', '--no-update-check'])
        self.assertEqual(build[2], '50120')
        # 不传端口时保留上次设置。
        self.assertEqual(self.run_sync().returncode, 0)
        self.assertEqual([c for c in self.calls() if c[0] == 'rbnx'][-1][2], '50120')
        self.assertEqual(len([c for c in self.calls() if c[0] == 'rbnx']), 1)
        # 真正修改源码后才重新构建。
        (self.base / 'workspace/robonix/changed.py').write_text('value = 1\n')
        self.assertEqual(self.run_sync().returncode, 0)
        self.assertEqual(len([c for c in self.calls() if c[0] == 'rbnx']), 2)

    def test_dry_run_is_rejected(self):
        self.assertNotEqual(self.run_sync('--dry-run').returncode, 0)
        self.assertEqual(self.calls(), [])

    def test_invalid_port_does_not_connect(self):
        for port in ('0', '65536', 'abc', '12;id'):
            self.assertNotEqual(self.run_sync('--scene-port', port).returncode, 0)
        self.assertEqual(self.calls(), [])

    def test_running_service_stops_sync(self):
        self.env['TEST_LOCK_FAIL'] = '1'
        self.assertNotEqual(self.run_sync().returncode, 0)
        self.assertEqual([c[0] for c in self.calls()], ['ssh'])

    def test_failed_build_keeps_previous_port(self):
        (self.deploy / 'run/scene.port').write_text('50108\n')
        self.env['TEST_BUILD_FAIL'] = '1'
        self.assertNotEqual(self.run_sync('--scene-port', '50120').returncode, 0)
        self.assertEqual((self.deploy / 'run/scene.port').read_text(), '50108\n')


if __name__ == '__main__':
    unittest.main()
