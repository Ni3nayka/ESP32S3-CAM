"""GUI callbacks without a display or serial devices."""
import importlib.util
from pathlib import Path
import subprocess
import sys
import unittest
from unittest.mock import Mock, patch

HAS_TK = importlib.util.find_spec('tkinter') is not None
if HAS_TK:
    from camera_gui import CameraGui


@unittest.skipUnless(HAS_TK, 'Tkinter not installed')
class GuiCallbacksTest(unittest.TestCase):
    def setUp(self):
        self.gui = CameraGui.__new__(CameraGui)
        self.gui.message = Mock()
        self.gui.client = Mock()
        self.gui.fields = {'port': Mock(get=lambda: '/fake')}
        self.gui.ip = '192.0.2.1'
        self.gui.active = {'transport': 'wifi', 'resolution': 'FHD',
                           'jpeg_quality': 12, 'codec': 'lossless'}
        self.gui.run = lambda operation, done=None: operation()

    def test_wifi_preview_uses_actual_receiver_arguments_and_releases_port(self):
        client = self.gui.client
        with patch('camera_gui.subprocess.Popen') as spawn:
            self.gui.preview('wifi')
        args = spawn.call_args.args[0]
        self.assertIn('--capture-mode', args)
        self.assertIn('lossless', args)
        self.assertIsNone(self.gui.client)
        client.close.assert_called_once()
        # argparse validates the same option spelling as the launched viewer.
        subprocess.run(args + ['--help'], check=True, capture_output=True, timeout=10)

    def test_wrong_transport_does_not_launch_second_video_stream(self):
        with patch('camera_gui.subprocess.Popen') as spawn:
            self.gui.preview('usb')
        spawn.assert_not_called()

    def test_empty_password_is_preserved_unless_open_network_selected(self):
        values = {'port': '/fake', 'transport': 'wifi', 'ssid': 'Test',
                  'password': '', 'resolution': 'FHD', 'jpeg_quality': '12',
                  'codec': 'jpeg', 'fps_limit': '0'}
        self.gui.fields = {k: Mock(get=Mock(return_value=v)) for k, v in values.items()}
        self.gui.gray = Mock(get=Mock(return_value=False))
        self.gui.open_network = Mock(get=Mock(return_value=False))
        self.gui.request = Mock()
        self.gui.apply()
        self.assertNotIn('password', self.gui.request.call_args_list[0].kwargs)
        self.gui.request.reset_mock()
        self.gui.open_network.get.return_value = True
        self.gui.apply()
        self.assertEqual(self.gui.request.call_args_list[0].kwargs['password'], '')
