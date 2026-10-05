#!/usr/bin/env python3
"""USB configuration client and CLI. Does not require ROS or OpenCV."""

import argparse
import getpass
import json
import math
import secrets
import struct
import time
import zlib

import serial
from serial.tools import list_ports

HEADER = struct.Struct('!4s4I')
MAX_REPLY = 16384
MAX_COMMAND = 1023


class ControlError(RuntimeError):
    pass


def ports():
    return [(p.device, p.description) for p in list_ports.comports()
            if (p.vid, p.pid) == (0x303A, 0x1001)]


def default_port():
    found = ports()
    if len(found) != 1:
        raise ControlError('Specify --port: expected exactly one ESP32-S3 USB device')
    return found[0][0]


class Controller:
    """Single owner, serialized requests. Never share the port with a viewer/ROS."""

    def __init__(self, port=None, timeout=30.0):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('timeout must be positive')
        self.timeout = timeout
        self.request_id = secrets.randbits(32)
        self.buffer = bytearray()
        self.connection = serial.Serial(port=None, baudrate=115200, timeout=0.1,
                                        write_timeout=2, xonxoff=False, rtscts=False,
                                        dsrdtr=False)
        self.connection.dtr = False
        self.connection.rts = False
        try:
            # OS exclusive locking when supported; still stop other camera users.
            if hasattr(self.connection, 'exclusive'):
                self.connection.exclusive = True
            self.connection.port = port or default_port()
            self.connection.open()
            self.connection.reset_input_buffer()
        except Exception:
            self.connection.close()
            raise

    def close(self):
        self.connection.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()

    def _fill(self, length, deadline):
        while len(self.buffer) < length:
            if time.monotonic() >= deadline:
                raise TimeoutError('No complete CTL1 response; check firmware and port ownership')
            self.buffer.extend(self.connection.read(min(4096, length - len(self.buffer))))

    def request(self, command, **values):
        if 'id' in values or 'cmd' in values:
            raise ValueError('reserved command fields')
        self.request_id = (self.request_id + 1) & 0xffffffff
        data = json.dumps({'id': self.request_id, 'cmd': command, **values},
                          ensure_ascii=False, separators=(',', ':'), allow_nan=False).encode('utf-8')
        if len(data) > MAX_COMMAND:
            raise ValueError('Command exceeds firmware line limit')
        wire = b'\n' + data + b'\n'
        if self.connection.write(wire) != len(wire):
            raise ControlError('Incomplete USB command write')
        deadline = time.monotonic() + self.timeout
        while True:
            self._fill(4, deadline)
            start = self.buffer.find(b'CTL1')
            if start < 0:
                del self.buffer[:-3]
                continue
            del self.buffer[:start]
            self._fill(HEADER.size, deadline)
            raw = bytes(self.buffer[:HEADER.size])
            _, request_id, length, crc, header_crc = HEADER.unpack(raw)
            if (zlib.crc32(raw[:-4]) != header_crc or not 1 <= length <= MAX_REPLY
                    or request_id != self.request_id):
                del self.buffer[0]
                continue
            self._fill(HEADER.size + length, deadline)
            payload = bytes(self.buffer[HEADER.size:HEADER.size + length])
            del self.buffer[:HEADER.size + length]
            if zlib.crc32(payload) != crc:
                raise ControlError('CTL1 payload CRC mismatch')
            reply = json.loads(payload)
            if not isinstance(reply, dict) or reply.get('id') != request_id:
                raise ControlError('Invalid CTL1 response')
            if reply.get('ok') is not True:
                raise ControlError(reply.get('error', 'Camera rejected command'))
            return reply


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', help='/dev/ttyACM0, /dev/serial/by-id/..., or COM8')
    parser.add_argument('--timeout', type=float, default=30)
    sub = parser.add_subparsers(dest='command', required=True)
    for command in ('ports', 'status', 'apply', 'save', 'discard'):
        sub.add_parser(command)
    reset = sub.add_parser('reset')
    reset.add_argument('--yes', action='store_true', required=True,
                       help='Confirm removing saved Wi-Fi credentials and selecting USB')
    config = sub.add_parser('config')
    config.add_argument('--transport', choices=('usb', 'wifi'))
    config.add_argument('--ssid')
    password = config.add_mutually_exclusive_group()
    password.add_argument('--ask-password', action='store_true')
    password.add_argument('--open-network', action='store_true', help='Explicitly clear password')
    config.add_argument('--resolution', choices=('QVGA', 'VGA', 'HD', 'FHD', 'QXGA'))
    config.add_argument('--jpeg-quality', type=int)
    config.add_argument('--codec', choices=('jpeg', 'lossless'))
    config.add_argument('--fps-limit', type=int)
    config.add_argument('--grayscale', choices=('true', 'false'))
    config.add_argument('--apply', action='store_true')
    config.add_argument('--save', action='store_true', help='Apply and save for future boots')
    args = parser.parse_args()
    try:
        if args.command == 'ports':
            for port, description in ports():
                print(f'{port}: {description}')
            return
        with Controller(args.port, args.timeout) as client:
            if args.command == 'config':
                values = {key: getattr(args, key) for key in
                          ('transport', 'ssid', 'resolution', 'jpeg_quality', 'codec', 'fps_limit')
                          if getattr(args, key) is not None}
                if args.grayscale is not None:
                    values['grayscale'] = args.grayscale == 'true'
                if args.ask_password:
                    values['password'] = getpass.getpass('Wi-Fi password: ')
                elif args.open_network:
                    values['password'] = ''
                reply = client.request('set_config', **values)
                if args.apply or args.save:
                    reply = client.request('apply')
                if args.save:
                    reply = client.request('save')
            else:
                reply = client.request({'status': 'get_status', 'reset': 'reset_config'}.get(
                    args.command, args.command))
            print(json.dumps(reply, ensure_ascii=False, indent=2))
    except (ControlError, OSError, ValueError, TimeoutError) as exc:
        parser.exit(1, f'Camera: {exc}\n')


if __name__ == '__main__':
    main()
