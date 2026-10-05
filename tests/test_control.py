"""Host protocol tests, no ESP32/ROS required."""
import json
import struct
import time
import unittest
import zlib
from unittest.mock import patch

from camera_control import Controller, ControlError, HEADER


def packet(request_id, payload=None):
    body = json.dumps(payload or {'id': request_id, 'ok': True}).encode()
    header = struct.pack('!4s3I', b'CTL1', request_id, len(body), zlib.crc32(body))
    return header + struct.pack('!I', zlib.crc32(header)) + body


class Port:
    def __init__(self, **_):
        self.buffer = bytearray()
        self.opened = self.closed = False
        self.mutate = lambda data: data

    def open(self):
        self.opened = True

    def close(self):
        self.closed = True

    def reset_input_buffer(self):
        self.buffer.clear()

    def write(self, data):
        self.last_command = json.loads(data)
        self.buffer.extend(self.mutate(packet(self.last_command['id'])))
        return len(data)

    def read(self, size):
        result = bytes(self.buffer[:min(3, size)])
        del self.buffer[:len(result)]
        if not result:
            time.sleep(.001)
        return result


class ControlTest(unittest.TestCase):
    def setUp(self):
        self.port = Port()
        mock = patch('camera_control.serial.Serial', return_value=self.port)
        mock.start()
        self.addCleanup(mock.stop)
        self.client = Controller('/fake', timeout=.1)
        self.addCleanup(self.client.close)

    def test_fragmented_reply_and_unicode_credentials(self):
        self.assertTrue(self.client.request('set_config', ssid='Камера', password='test1234')['ok'])
        self.assertEqual(self.port.last_command['ssid'], 'Камера')
        self.assertFalse(self.port.dtr)
        self.assertFalse(self.port.rts)

    def test_resynchronizes_after_noise_wrong_id_and_bad_header(self):
        def corrupt(data):
            broken = bytearray(data[:HEADER.size])
            broken[8:12] = b'\xff' * 4
            return b'boot noise' + packet(0) + broken + data
        self.port.mutate = corrupt
        self.assertTrue(self.client.request('get_status')['ok'])

    def test_payload_crc_rejected(self):
        self.port.mutate = lambda data: data[:-1] + b'!'
        with self.assertRaisesRegex(ControlError, 'CRC'):
            self.client.request('get_status')

    def test_error_reply(self):
        self.port.mutate = lambda data: packet(self.client.request_id, {
            'id': self.client.request_id, 'ok': False, 'error': 'unsupported transport'})
        with self.assertRaisesRegex(ControlError, 'unsupported transport'):
            self.client.request('set_config', transport='both')

    def test_timeout_and_line_limit(self):
        self.port.mutate = lambda data: b''
        with self.assertRaises(TimeoutError):
            self.client.request('get_status')
        with self.assertRaises(ValueError):
            self.client.request('set_config', ssid='X' * 1100)

    def test_context_closes_port(self):
        with self.client:
            self.client.request('get_status')
        self.assertTrue(self.port.closed)


if __name__ == '__main__':
    unittest.main()
