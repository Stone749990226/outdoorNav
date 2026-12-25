"""验证启动不控制底盘、网页操作只影响用户选择的设置。"""
import importlib.util
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[2]
REPO = ROOT / 'robonix'
SCRIPTS = REPO / 'robots/deep-robotics-lynx-s10/deploy/outdoor/scripts'
sys.path.insert(0, str(REPO / 'primitives/chassis/deep_robotics_lynx_s10/ros2'))
from lynx_chassis import prepare


def load(name):
    spec = importlib.util.spec_from_file_location(name, SCRIPTS / (name + '.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class NavigationControlsTest(unittest.TestCase):
    def setUp(self):
        host = patch.object(prepare, 'HOST', '127.0.0.1')
        host.start()
        self.addCleanup(host.stop)

    def test_start_only_launches_boot(self):
        module = load('start_navigation')
        boot = Mock(returncode=0)
        boot.poll.return_value = 0
        with patch.object(module.os, 'chdir'), patch.dict(module.os.environ, SCENE_WEB_PORT='50120'), \
                patch.object(module.subprocess, 'Popen', return_value=boot) as launch:
            self.assertEqual(module.main(), 0)
        launch.assert_called_once_with(['rbnx', 'boot', '-f', 'robonix_manifest.yaml',
                                       '--no-update-check', '-v'], start_new_session=True)

    def test_mode_zero_does_not_change_gait_or_stand(self):
        module = prepare
        with patch.object(sys, 'argv', ['prepare_chassis', '--mode', '0']), \
                patch.object(module, 'status', return_value={'ControlUsageMode': 1}), \
                patch.object(module, 'send') as send, \
                patch.object(module, 'wait_state', return_value={'ControlUsageMode': 0}):
            self.assertEqual(module.main(), 0)
        send.assert_called_once_with('mode', {'Mode': 0})

    def test_stairs_confirmed_independently_of_navigation_readiness(self):
        module = prepare
        with patch.object(sys, 'argv', ['prepare_chassis', '--gait', 'stairs']), \
                patch.object(module, 'status', return_value={'Gait': 12290}), \
                patch.object(module, 'send') as send, \
                patch.object(module, 'wait_state', return_value={'Gait': 12291}):
            self.assertEqual(module.main(), 0)
        send.assert_called_once_with('gait', {'GaitParam': 12291, 'ActionParam': 0})

    def test_crouch_sends_only_crouch_and_confirms_feedback(self):
        module = prepare
        with patch.object(sys, 'argv', ['prepare_chassis', '--crouch']), \
                patch.object(module, 'status', return_value={'MotionState': 17}), \
                patch.object(module, 'send') as send, \
                patch.object(module, 'wait_state', return_value={'MotionState': 4}):
            self.assertEqual(module.main(), 0)
        send.assert_called_once_with('motion', {'MotionParam': 4})

    def test_no_feedback_sends_no_control(self):
        module = prepare
        with patch.object(sys, 'argv', ['prepare_chassis', '--stand']), \
                patch.object(module, 'status', return_value={}), \
                patch.object(module, 'send') as send:
            self.assertEqual(module.main(), 1)
        send.assert_not_called()
