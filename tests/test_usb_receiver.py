"""Protocol fault tests and an end-to-end serial test using a POSIX pseudo-terminal."""

import os
from pathlib import Path
import select
import struct
import subprocess
import sys
import tempfile
import threading
import time
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import zlib

import serial

from esp32_cam_usb_receiver import (
    CameraError, Frame, FrameReader, MAX_JPEG_SIZE, ProtocolError, find_port,
)


def packet(request_id, jpeg=b"\xff\xd8test\xff\xd9", width=2048, height=1536,
           magic=b"CAM2", timing=123, size=None):
    prefix = struct.pack("!4s6I", magic, request_id, len(jpeg) if size is None else size,
                         width, height, timing, zlib.crc32(jpeg))
    return prefix + struct.pack("!I", zlib.crc32(prefix)) + jpeg


class FragmentedPort:
    """Serial-like reads, including empty timeout reads between fragments."""

    def __init__(self, data, fragment=7):
        self.data = bytearray(data)
        self.fragment = fragment
        self.calls = 0

    @property
    def in_waiting(self):
        return len(self.data)

    def read(self, count):
        self.calls += 1
        if self.calls % 3 == 0 or not self.data:
            time.sleep(0.0001)
            return b""
        count = min(count, self.fragment)
        result = bytes(self.data[:count])
        del self.data[:count]
        return result


class ProtocolTests(unittest.TestCase):
    def test_split_packets_noise_and_stale_truncated_frame(self):
        damaged_header = bytearray(packet(123)[:32])
        damaged_header[8] ^= 0x80
        # The old frame claims 100 KB, but its data ends before the next response.
        old = packet(122, b"\xff\xd8old", size=100000)
        wire = b"boot message\r\nCA" + old + damaged_header + packet(123)
        for fragment in (1, 3, 17, 65536):
            with self.subTest(fragment=fragment):
                frame = FrameReader(FragmentedPort(wire, fragment)).receive(123, 1)
                self.assertEqual((frame.width, frame.height), (2048, 1536))
                self.assertEqual(frame.jpeg, b"\xff\xd8test\xff\xd9")

    def test_coalesced_responses_are_preserved(self):
        reader = FrameReader(FragmentedPort(packet(10) + packet(11), 65536))
        self.assertEqual(reader.receive(10, 1).request_id, 10)
        self.assertEqual(reader.receive(11, 1).request_id, 11)

    def test_payload_corruption_is_rejected(self):
        wire = bytearray(packet(123))
        wire[-3] ^= 1
        with self.assertRaisesRegex(ProtocolError, "CRC mismatch"):
            FrameReader(FragmentedPort(wire)).receive(123, 1)

    def test_oversized_length_is_rejected_without_reading_payload(self):
        wire = packet(123, b"", size=MAX_JPEG_SIZE + 1)
        with self.assertRaisesRegex(ProtocolError, "length or dimensions"):
            FrameReader(FragmentedPort(wire)).receive(123, 1)

    def test_invalid_dimensions_are_rejected(self):
        with self.assertRaises(ProtocolError):
            FrameReader(FragmentedPort(packet(123, width=99999))).receive(123, 1)

    def test_jpeg_markers_are_checked_even_with_valid_crc(self):
        with self.assertRaisesRegex(ProtocolError, "markers"):
            FrameReader(FragmentedPort(packet(123, b"not a JPEG"))).receive(123, 1)

    def test_truncated_payload_has_total_deadline(self):
        reader = FrameReader(FragmentedPort(packet(123)[:-3]))
        started = time.monotonic()
        with self.assertRaises(TimeoutError):
            reader.receive(123, 0.03)
        self.assertLess(time.monotonic() - started, 0.5)

    def test_camera_error_is_reported(self):
        wire = packet(123, b"", width=0, height=0, magic=b"ERR2", timing=4)
        with self.assertRaisesRegex(CameraError, "OV3660"):
            FrameReader(FragmentedPort(wire)).receive(123, 1)

    def test_save_preserves_exact_bytes(self):
        jpeg = b"\xff\xd8original bytes\xff\xd9"
        frame = Frame(1, 2048, 1536, 20, jpeg)
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "frame.jpg"
            frame.save(path)
            self.assertEqual(path.read_bytes(), jpeg)

    def test_port_detection_does_not_choose_arbitrarily(self):
        candidates = [SimpleNamespace(vid=0x303A, pid=0x1001, device="COM8")]
        with patch("esp32_cam_usb_receiver.list_ports.comports", return_value=candidates):
            self.assertEqual(find_port(), "COM8")
            candidates.append(SimpleNamespace(vid=0x303A, pid=0x1001, device="COM9"))
            with self.assertRaisesRegex(OSError, "Several"):
                find_port()
        with patch("esp32_cam_usb_receiver.list_ports.comports", return_value=[]):
            with self.assertRaises(serial.SerialException):
                find_port()


@unittest.skipUnless(os.name == "posix", "PTY integration test requires POSIX")
class SerialIntegrationTests(unittest.TestCase):
    def test_real_serial_capture_cli_saves_full_resolution_jpeg(self):
        import cv2
        import numpy as np
        import pty

        # A detailed 3 MP fixture exercises reads far larger than USB packets.
        image = np.random.default_rng(42).integers(0, 256, (1536, 2048, 3), dtype=np.uint8)
        ok, encoded = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 65])
        self.assertTrue(ok)
        jpeg = encoded.tobytes()
        self.assertLess(len(jpeg), MAX_JPEG_SIZE)
        master, slave = pty.openpty()
        device = os.ttyname(slave)
        requests = []
        failures = []
        stop = threading.Event()

        def emulate_camera():
            pending = bytearray()
            try:
                while not stop.is_set():
                    ready, _, _ = select.select([master], [], [], 0.1)
                    if not ready:
                        continue
                    pending.extend(os.read(master, 1024))
                    while b"\n" in pending:
                        line, _, rest = pending.partition(b"\n")
                        pending[:] = rest
                        if not line:
                            continue
                        verb, request_id, resolution, quality = line.decode("ascii").split()
                        requests.append((verb, resolution, quality))
                        response = b"boot noise\r\n" + packet(int(request_id), jpeg)
                        offset = 0
                        while offset < len(response) and not stop.is_set():
                            _, writable, _ = select.select([], [master], [], 0.1)
                            if writable:
                                offset += os.write(master, response[offset:offset + 4093])
            except Exception as error:
                failures.append(error)

        thread = threading.Thread(target=emulate_camera, daemon=True)
        thread.start()
        try:
            with tempfile.TemporaryDirectory() as directory:
                result = subprocess.run(
                    [sys.executable, "esp32_cam_usb_receiver.py", "--port", device,
                     "--no-display", "--frames", "2", "--save-dir", directory],
                    cwd=Path(__file__).resolve().parents[1] / 'tools', capture_output=True,
                    text=True, timeout=20,
                )
                self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
                files = list(Path(directory).glob("*.jpg"))
                self.assertEqual(len(files), 2)
                for path in files:
                    self.assertEqual(path.read_bytes(), jpeg)
                    self.assertEqual(cv2.imread(str(path)).shape, (1536, 2048, 3))
                self.assertEqual(requests, [("GET", "QXGA", "8")] * 2)
                self.assertFalse(failures)
        finally:
            stop.set()
            thread.join(timeout=2)
            os.close(master)
            os.close(slave)


if __name__ == "__main__":
    unittest.main()
