#!/usr/bin/env python3
"""Receive full-resolution JPEG images from the Waveshare OV3660 over USB."""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import math
from pathlib import Path
import secrets
import struct
import sys
import time
import zlib

import serial
from serial.tools import list_ports


HEADER = struct.Struct("!4s7I")
MAX_JPEG_SIZE = 2 * 1024 * 1024
RESOLUTIONS = {
    "QVGA": (320, 240),
    "VGA": (640, 480),
    "HD": (1280, 720),
    "FHD": (1920, 1080),
    "QXGA": (2048, 1536),
}
ERRORS = {
    1: "PSRAM is unavailable; check the board and qio_opi build settings",
    2: "board I2C/CH32V003 initialization failed",
    3: "camera initialization failed; check the camera cable and power",
    4: "this firmware requires the OV3660 sensor",
    5: "the sensor rejected the requested image settings",
    6: "camera capture timed out; check the camera cable and power",
    7: "invalid or oversized JPEG; try a higher --jpeg-quality number, e.g. 12",
    8: "captured dimensions differ from the requested resolution",
    9: "invalid resolution or JPEG quality in the request",
    10: "video transport is Wi-Fi; select USB with camera_control.py or camera_gui.py",
}


class ProtocolError(ValueError):
    """A response failed integrity or format validation."""


class CameraError(RuntimeError):
    """An explicit error returned by the camera firmware."""

    def __init__(self, code: int):
        self.code = code
        super().__init__(f"Camera error {code}: {ERRORS.get(code, 'unknown error')}")


@dataclass(frozen=True)
class Frame:
    request_id: int
    width: int
    height: int
    capture_ms: int
    jpeg: bytes

    def decode(self):
        """Return an OpenCV BGR image; the original JPEG remains available."""
        import cv2
        import numpy as np

        image = cv2.imdecode(np.frombuffer(self.jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
        if image is None or image.shape[:2] != (self.height, self.width):
            raise ProtocolError("JPEG cannot be decoded at the declared dimensions")
        return image

    def save(self, path: str | Path) -> None:
        """Write exactly the sensor's JPEG, with no scaling or recompression."""
        Path(path).write_bytes(self.jpeg)


class FrameReader:
    """Incremental parser with bounded lengths, CRC checks and resynchronization."""

    def __init__(self, connection):
        self.connection = connection
        self.buffer = bytearray()

    def _fill(self, size: int, deadline: float) -> None:
        while len(self.buffer) < size:
            if time.monotonic() >= deadline:
                raise TimeoutError("Timed out waiting for a complete USB camera response")
            count = min(65536, max(size - len(self.buffer), self.connection.in_waiting))
            # A configured short serial timeout bounds each individual read.
            self.buffer.extend(self.connection.read(count))

    def receive(self, request_id: int, timeout: float) -> Frame:
        deadline = time.monotonic() + timeout
        while True:
            self._fill(4, deadline)
            positions = [self.buffer.find(magic) for magic in (b"CAM2", b"ERR2")]
            positions = [position for position in positions if position >= 0]
            if not positions:
                # Preserve a possible magic prefix split across reads.
                del self.buffer[:-3]
                continue
            del self.buffer[:min(positions)]
            self._fill(HEADER.size, deadline)
            header = bytes(self.buffer[:HEADER.size])
            magic, received_id, size, width, height, timing, crc, header_crc = HEADER.unpack(header)
            if zlib.crc32(header[:-4]) != header_crc or received_id != request_id:
                # Do not trust or skip the payload length of a stale/corrupt header:
                # its payload may have been truncated by a previous disconnect.
                del self.buffer[0]
                continue
            if magic == b"ERR2":
                del self.buffer[:HEADER.size]
                if size or width or height or crc:
                    raise ProtocolError("Malformed camera error response")
                raise CameraError(timing)
            if not 4 <= size <= MAX_JPEG_SIZE or (width, height) not in RESOLUTIONS.values():
                raise ProtocolError("Invalid JPEG length or dimensions in USB header")
            self._fill(HEADER.size + size, deadline)
            jpeg = bytes(self.buffer[HEADER.size:HEADER.size + size])
            del self.buffer[:HEADER.size + size]
            if zlib.crc32(jpeg) != crc:
                raise ProtocolError("JPEG CRC mismatch: incomplete or damaged USB response")
            if not jpeg.startswith(b"\xff\xd8") or not jpeg.endswith(b"\xff\xd9"):
                raise ProtocolError("Invalid JPEG start/end markers")
            return Frame(received_id, width, height, timing, jpeg)


def find_port() -> str:
    ports = [p.device for p in list_ports.comports() if (p.vid, p.pid) == (0x303A, 0x1001)]
    if len(ports) == 1:
        return ports[0]
    if not ports:
        raise serial.SerialException("ESP32-S3 USB port not found; connect the board or use --port")
    raise OSError(f"Several ESP32 USB ports found: {', '.join(ports)}; select --port")


class UsbCamera:
    """Synchronous capture API. Each call requests exactly one fresh JPEG."""

    def __init__(self, port: str | None = None, timeout: float = 30.0):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("timeout must be positive and finite")
        self.timeout = timeout
        self.connection = serial.Serial(
            port=None, baudrate=115200, timeout=min(0.1, timeout), write_timeout=2,
            xonxoff=False, rtscts=False, dsrdtr=False,
        )
        # Set before open: avoid intentionally toggling ESP download/reset lines.
        self.connection.dtr = False
        self.connection.rts = False
        self.connection.port = port or find_port()
        self.connection.open()
        try:
            self.connection.reset_input_buffer()
        except Exception:
            self.connection.close()
            raise
        self.reader = FrameReader(self.connection)
        self.request_id = secrets.randbits(32)

    def capture(self, resolution: str = "QXGA", quality: int = 8) -> Frame:
        if resolution not in RESOLUTIONS or not isinstance(quality, int) or not 4 <= quality <= 63:
            raise ValueError("Use QVGA/VGA/HD/FHD/QXGA and an integer JPEG quality in 4..63")
        self.request_id = (self.request_id + 1) & 0xFFFFFFFF
        # Leading newline clears a partial request left by a stopped host process.
        command = f"\nGET {self.request_id} {resolution} {quality}\n".encode("ascii")
        if self.connection.write(command) != len(command):
            raise ProtocolError("Could not send the complete capture request")
        frame = self.reader.receive(self.request_id, self.timeout)
        if (frame.width, frame.height) != RESOLUTIONS[resolution]:
            raise ProtocolError("Firmware returned a different resolution than requested")
        return frame

    def close(self) -> None:
        self.connection.close()

    def __enter__(self) -> UsbCamera:
        return self

    def __exit__(self, *_args) -> None:
        self.close()


def positive_seconds(value: str) -> float:
    result = float(value)
    if not math.isfinite(result) or result <= 0:
        raise argparse.ArgumentTypeError("must be a positive, finite number")
    return result


def nonnegative_int(value: str) -> int:
    result = int(value)
    if result < 0:
        raise argparse.ArgumentTypeError("must be nonnegative")
    return result


def parse_args(argv=None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="USB port (e.g. /dev/ttyACM0 or COM8); default: detect ESP32-S3")
    parser.add_argument("--list-ports", action="store_true", help="list serial ports and exit")
    parser.add_argument("--resolution", choices=RESOLUTIONS, default="QXGA")
    parser.add_argument("--jpeg-quality", type=int, choices=range(4, 64), default=8, metavar="4..63",
                        help="lower means better quality/larger JPEG; default: 8")
    parser.add_argument("--timeout", type=positive_seconds, default=30.0, help="response deadline in seconds")
    parser.add_argument("--no-display", action="store_true", help="capture without opening a window")
    parser.add_argument("--save-dir", type=Path, help="save every original JPEG to this directory")
    parser.add_argument("--frames", type=nonnegative_int, default=0, help="stop after N frames; 0: continuous")
    return parser.parse_args(argv)


def save_frame(frame: Frame, directory: Path) -> Path:
    directory.mkdir(parents=True, exist_ok=True)
    path = directory / f"camera_{time.time_ns()}_{frame.request_id:08x}.jpg"
    frame.save(path)
    return path


def run(args: argparse.Namespace) -> int:
    import cv2

    window = "Waveshare USB camera | Q/Esc: quit | S: save original JPEG"
    count = 0
    window_created = False
    try:
        while args.frames == 0 or count < args.frames:
            try:
                with UsbCamera(args.port, args.timeout) as camera:
                    print(f"USB: {camera.connection.port}; {args.resolution}; JPEG quality={args.jpeg_quality}")
                    while args.frames == 0 or count < args.frames:
                        started = time.monotonic()
                        frame = camera.capture(args.resolution, args.jpeg_quality)
                        image = frame.decode()
                        elapsed = time.monotonic() - started
                        count += 1
                        print(f"frame={count} {frame.width}x{frame.height} JPEG={len(frame.jpeg)} B "
                              f"capture={frame.capture_ms} ms total={elapsed:.3f} s")
                        saved = save_frame(frame, args.save_dir) if args.save_dir else None
                        if not args.no_display:
                            if not window_created:
                                cv2.namedWindow(window, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
                                cv2.resizeWindow(window, 1024, 768)
                                window_created = True
                            cv2.imshow(window, image)
                            key = cv2.waitKey(1) & 0xFF
                            if key in (ord("q"), 27) or cv2.getWindowProperty(window, cv2.WND_PROP_VISIBLE) < 1:
                                return 0
                            if key == ord("s"):
                                saved = saved or save_frame(frame, Path("screenshots"))
                                print(f"Saved: {saved}")
            except CameraError as error:
                print(error, file=sys.stderr)
                return 1
            except (serial.SerialException, TimeoutError, ProtocolError) as error:
                print(f"USB stream interrupted: {error}; reconnecting in 2 s (Ctrl+C to quit)", file=sys.stderr)
                time.sleep(2)
    except KeyboardInterrupt:
        return 0
    finally:
        if window_created:
            cv2.destroyAllWindows()
    return 0


def main(argv=None) -> int:
    args = parse_args(argv)
    if args.list_ports:
        for port in list_ports.comports():
            print(f"{port.device}: {port.description} [{port.hwid}]")
        return 0
    try:
        return run(args)
    except OSError as error:
        print(error, file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
