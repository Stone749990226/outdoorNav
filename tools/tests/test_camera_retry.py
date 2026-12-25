"""A failed availability probe must not prevent a later camera selection."""
import importlib.util
from pathlib import Path
import sys
import threading
import time
import unittest
from unittest.mock import Mock
from urllib.request import urlopen


class CameraRetryTest(unittest.TestCase):
    def test_failed_probe_can_be_retried_by_frame_request(self):
        root = Path(__file__).resolve().parents[2] / 'robonix/robots/deep-robotics-lynx-s10/tools/camera_view'
        sys.path.insert(0, str(root))
        self.addCleanup(sys.path.remove, str(root))
        spec = importlib.util.spec_from_file_location('camera_retry', root / 'server.py')
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        camera = Mock(available=False, settings={'fps': 1.})
        camera.name = 'front'
        camera.snapshot.return_value = (b'jpeg', time.monotonic(), time.time())
        module.Handler.service = Mock()
        module.Handler.service.camera.return_value = camera
        server = module.ThreadingHTTPServer(('127.0.0.1', 0), module.Handler)
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            with urlopen(f'http://127.0.0.1:{server.server_port}/frame?cam=front', timeout=2) as response:
                self.assertEqual(response.status, 200)
                self.assertEqual(response.read(), b'jpeg')
            camera.start.assert_called_once()
        finally:
            server.shutdown()
            server.server_close()
            thread.join(timeout=1)
