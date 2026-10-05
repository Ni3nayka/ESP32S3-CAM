#!/usr/bin/env python3
"""Reliable TCP receiver for the Waveshare ESP32-S3 camera."""

from __future__ import annotations

import argparse
import ipaddress
import socket
import struct
import time
import zlib
from pathlib import Path

import cv2
import numpy as np


HEADER = struct.Struct("!4s5I")
MAGIC = b"CAM1"
LOSSLESS_MAGIC = b"RAW1"
MAX_JPEG_SIZE = 5 * 1024 * 1024
MAX_RAW_SIZE = 5 * 1024 * 1024
MAX_LOSSLESS_PAYLOAD_SIZE = 6 * 1024 * 1024
CHUNK_HEADER = struct.Struct("!H")
WINDOW_NAME = (
    "Waveshare camera - 1:QVGA 2:VGA 3:HD 4:FHD  +/-:JPEG  S:snapshot F:fullscreen E:expanded Q:exit"
)
EXPANDED_WINDOW_NAME = "Waveshare camera - expanded view (E: close, Q: exit)"
RESOLUTION_KEYS = {
    ord("1"): "QVGA",
    ord("2"): "VGA",
    ord("3"): "HD",
    ord("4"): "FHD",
}
NETWORK_MODES = ("auto", "direct", "vpn")


def local_ipv4_addresses() -> set[str]:
    """Return locally assigned IPv4 addresses without requiring psutil."""
    return {
        item[4][0]
        for item in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET)
        if not item[4][0].startswith("127.")
    }


def select_direct_source_address(target_address: str) -> str | None:
    target_network = ipaddress.ip_network(f"{target_address}/24", strict=False)
    for address in sorted(local_ipv4_addresses()):
        if ipaddress.ip_address(address) in target_network:
            return address
    return None


def receive_exact(connection: socket.socket, length: int) -> bytes:
    chunks: list[bytes] = []
    remaining = length
    while remaining:
        chunk = connection.recv(remaining)
        if not chunk:
            raise ConnectionError("camera closed the TCP connection")
        chunks.append(chunk)
        remaining -= len(chunk)
    return b"".join(chunks)


def receive_lossless_payload(connection: socket.socket, raw_size: int) -> tuple[bytes, int]:
    if not 0 < raw_size <= MAX_RAW_SIZE:
        raise ValueError(f"invalid lossless raw size: {raw_size}")
    chunks: list[bytes] = []
    compressed_size = 0
    while True:
        chunk_size = CHUNK_HEADER.unpack(receive_exact(connection, CHUNK_HEADER.size))[0]
        if chunk_size == 0:
            break
        compressed_size += chunk_size
        if compressed_size > MAX_LOSSLESS_PAYLOAD_SIZE:
            raise ValueError(f"lossless payload exceeds {MAX_LOSSLESS_PAYLOAD_SIZE} bytes")
        chunks.append(receive_exact(connection, chunk_size))
    raw = zlib.decompress(b"".join(chunks))
    if len(raw) != raw_size:
        raise ValueError(f"lossless frame is {len(raw)} bytes, expected {raw_size}")
    return raw, compressed_size + CHUNK_HEADER.size * (len(chunks) + 1)


def receive_frame(connection: socket.socket) -> tuple[int, int, int, int, np.ndarray, int, str]:
    raw_header = receive_exact(connection, HEADER.size)
    magic, frame_id, payload_size, width, height, capture_ms = HEADER.unpack(raw_header)
    if magic == MAGIC:
        if not 0 < payload_size <= MAX_JPEG_SIZE:
            raise ValueError(f"invalid JPEG size: {payload_size}")
        jpeg = receive_exact(connection, payload_size)
        image = cv2.imdecode(np.frombuffer(jpeg, dtype=np.uint8), cv2.IMREAD_COLOR)
        if image is None:
            raise ValueError(f"frame {frame_id}: OpenCV could not decode JPEG")
        return frame_id, width, height, capture_ms, image, len(jpeg), "JPEG"
    if magic == LOSSLESS_MAGIC:
        raw, wire_size = receive_lossless_payload(connection, payload_size)
        if payload_size != width * height * 2:
            raise ValueError(
                f"lossless frame {frame_id}: {payload_size} bytes do not match {width}x{height} RGB565"
            )
        rgb565 = np.frombuffer(raw, dtype=np.uint8).reshape((height, width, 2))
        image = cv2.cvtColor(rgb565, cv2.COLOR_BGR5652BGR)
        return frame_id, width, height, capture_ms, image, wire_size, "LOSSLESS"
    raise ValueError(f"invalid stream magic: {magic!r}")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--host",
        default="waveshare-cam.local",
        help="camera IP or mDNS name (default: waveshare-cam.local)",
    )
    parser.add_argument("--port", type=int, default=1000)
    parser.add_argument(
        "--network-mode",
        choices=NETWORK_MODES,
        default="auto",
        help="auto: direct subnet when available, then system route; direct: require direct subnet; vpn: system route only",
    )
    parser.add_argument(
        "--bind-address",
        help="explicit local IPv4 source address; overrides automatic direct-address selection",
    )
    parser.add_argument("--timeout", type=float, default=20.0)
    parser.add_argument("--no-display", action="store_true")
    parser.add_argument("--save-dir", type=Path)
    parser.add_argument(
        "--screenshots",
        type=Path,
        default=Path("screenshots"),
        help="directory for snapshots made with S (default: screenshots)",
    )
    parser.add_argument("--window-width", type=int, default=1280)
    parser.add_argument("--fullscreen", action="store_true")
    parser.add_argument(
        "--expanded-window",
        action="store_true",
        help="open a second window that fills the screen and scales each frame automatically",
    )
    parser.add_argument(
        "--split-view",
        action="store_true",
        help="show received and enlarged views side by side in one window",
    )
    parser.add_argument(
        "--resolution",
        choices=("QVGA", "VGA", "HD", "FHD"),
        default="FHD",
        help="initial stream resolution (default: FHD)",
    )
    parser.add_argument(
        "--capture-mode",
        choices=("jpeg", "lossless"),
        default="jpeg",
        help="jpeg for real-time video; lossless for Deflate-compressed RGB565 frames",
    )
    parser.add_argument(
        "--jpeg-quality",
        type=int,
        choices=range(4, 64),
        default=12,
        metavar="4..63",
        help="initial JPEG quality; lower values mean better quality (default: 12)",
    )
    parser.add_argument(
        "--adaptive-quality",
        action="store_true",
        help="adapt JPEG compression to preserve detail while maintaining target FPS",
    )
    parser.add_argument(
        "--target-fps",
        type=float,
        default=5.0,
        help="minimum FPS for --adaptive-quality (default: 5.0)",
    )
    parser.add_argument(
        "--max-bitrate-mbps",
        type=float,
        default=3.0,
        help="bitrate ceiling for --adaptive-quality (default: 3.0)",
    )
    return parser.parse_args()


def connect_camera(args: argparse.Namespace) -> socket.socket:
    target_address = socket.gethostbyname(args.host)
    source_address = args.bind_address
    if not source_address and args.network_mode in ("auto", "direct"):
        source_address = select_direct_source_address(target_address)
    if args.network_mode == "direct" and not source_address:
        raise OSError(
            f"direct mode requires a local address in {target_address}/24; "
            "use --bind-address or select --network-mode vpn"
        )

    connection = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    connection.settimeout(args.timeout)
    if source_address:
        connection.bind((source_address, 0))
        print(f"Network mode={args.network_mode}, source={source_address}, target={target_address}")
    else:
        print(f"Network mode={args.network_mode}, using system route to {target_address}")
    connection.connect((target_address, args.port))
    return connection


def send_control(connection: socket.socket, command: str) -> None:
    connection.sendall(f"{command}\n".encode("ascii"))
    print(f"Control: {command}")


def open_expanded_window() -> None:
    """Create a second screen-filling view and preserve frame proportions."""
    cv2.namedWindow(EXPANDED_WINDOW_NAME, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
    cv2.setWindowProperty(
        EXPANDED_WINDOW_NAME,
        cv2.WND_PROP_FULLSCREEN,
        cv2.WINDOW_FULLSCREEN,
    )


def fit_in_panel(image: np.ndarray, width: int, height: int) -> np.ndarray:
    """Letterbox an image into a panel without changing its aspect ratio."""
    canvas = np.zeros((height, width, 3), dtype=np.uint8)
    scale = min(width / image.shape[1], height / image.shape[0])
    resized = cv2.resize(
        image,
        (max(1, round(image.shape[1] * scale)), max(1, round(image.shape[0] * scale))),
        interpolation=cv2.INTER_LINEAR,
    )
    top = (height - resized.shape[0]) // 2
    left = (width - resized.shape[1]) // 2
    canvas[top : top + resized.shape[0], left : left + resized.shape[1]] = resized
    return canvas


def make_split_view(
    received_preview: np.ndarray,
    enlarged_preview: np.ndarray,
    width: int,
    height: int,
    source_label: str,
) -> np.ndarray:
    """Compose received JPEG and enlarged views into one screen-sized frame."""
    divider = 8
    left_width = max(320, round((width - divider) * 0.38))
    right_width = width - divider - left_width
    left = fit_in_panel(received_preview, left_width, height)
    right = fit_in_panel(enlarged_preview, right_width, height)
    cv2.putText(
        left,
        source_label,
        (16, 36),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.72,
        (70, 255, 70),
        2,
        cv2.LINE_AA,
    )
    cv2.putText(
        right,
        "Enlarged decoded view",
        (16, 36),
        cv2.FONT_HERSHEY_SIMPLEX,
        0.72,
        (70, 255, 70),
        2,
        cv2.LINE_AA,
    )
    return np.hstack((left, np.zeros((height, divider, 3), dtype=np.uint8), right))


def run_stream(args: argparse.Namespace) -> bool:
    print(f"Connecting to {args.host}:{args.port} ...")
    with connect_camera(args) as connection:
        connection.settimeout(args.timeout)
        print("Connected. Press Q in the image window to stop.")
        selected_resolution = args.resolution
        jpeg_quality = args.jpeg_quality
        capture_mode = args.capture_mode.upper()
        # Return to JPEG before changing resolution. If a previous lossless
        # Full HD request failed, this guarantees a fresh framebuffer is
        # allocated at the requested (typically HD) resolution next.
        if capture_mode == "LOSSLESS":
            send_control(connection, "MODE JPEG")
        send_control(connection, f"RES {selected_resolution}")
        send_control(connection, f"MODE {capture_mode}")
        if capture_mode == "JPEG":
            send_control(connection, f"QUALITY {jpeg_quality}")

        if args.save_dir:
            args.save_dir.mkdir(parents=True, exist_ok=True)
        if not args.no_display:
            cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_NORMAL | cv2.WINDOW_KEEPRATIO)
            preview_height = max(360, round(args.window_width * 9 / 16))
            cv2.resizeWindow(WINDOW_NAME, args.window_width, preview_height)
            if args.fullscreen:
                cv2.setWindowProperty(WINDOW_NAME, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)
            if args.expanded_window and not args.split_view:
                open_expanded_window()

        frames = 0
        received_bytes = 0
        stats_started_at = time.monotonic()
        display_fps = 0.0
        display_mbps = 0.0
        fullscreen = args.fullscreen
        expanded_window_open = args.expanded_window and not args.split_view
        next_quality_adjustment_at = time.monotonic() + 3.0
        while True:
            frame_id, width, height, capture_ms, image, wire_size, source_codec = receive_frame(
                connection
            )
            if image.shape[1] != width or image.shape[0] != height:
                raise ValueError(
                    f"frame {frame_id}: header is {width}x{height}, decoded image is "
                    f"{image.shape[1]}x{image.shape[0]}"
                )

            if args.save_dir:
                extension = "png" if source_codec == "LOSSLESS" else "jpg"
                cv2.imwrite(str(args.save_dir / f"frame_{frame_id:010d}.{extension}"), image)

            frames += 1
            received_bytes += wire_size
            elapsed = time.monotonic() - stats_started_at
            if elapsed >= 1.0:
                display_fps = frames / elapsed
                display_mbps = received_bytes * 8 / elapsed / 1_000_000
                print(
                    f"frame={frame_id} resolution={width}x{height} "
                    f"capture={capture_ms}ms fps={display_fps:.2f} "
                    f"network={display_mbps:.2f}Mbps"
                )
                frames = 0
                received_bytes = 0
                stats_started_at = time.monotonic()

                # JPEG values are inverted: 4 retains the most detail and 63
                # applies the strongest compression. Adjust slowly, with
                # hysteresis, so quality does not oscillate on normal Wi-Fi
                # jitter. The received JPEG is never recompressed on the PC.
                if (
                    args.adaptive_quality
                    and source_codec == "JPEG"
                    and time.monotonic() >= next_quality_adjustment_at
                ):
                    new_quality = jpeg_quality
                    if display_fps < args.target_fps * 0.92:
                        new_quality = min(63, jpeg_quality + 4)
                    elif (
                        display_fps > args.target_fps * 1.12
                        and display_mbps < args.max_bitrate_mbps * 0.88
                    ):
                        new_quality = max(4, jpeg_quality - 2)
                    if new_quality != jpeg_quality:
                        jpeg_quality = new_quality
                        send_control(connection, f"QUALITY {jpeg_quality}")
                        print(
                            f"Adaptive JPEG quality={jpeg_quality} "
                            f"target_fps={args.target_fps:.1f}"
                        )
                    next_quality_adjustment_at = time.monotonic() + 3.0

            if not args.no_display:
                preview = image.copy()
                overlay = (
                    f"{width}x{height}  {display_fps:.1f} FPS  "
                    f"{display_mbps:.2f} Mbps  capture {capture_ms} ms  "
                    f"{source_codec}"
                    + (f" q={jpeg_quality}" if source_codec == "JPEG" else " RGB565+Deflate")
                    + f"  net={args.network_mode}  frame {frame_id}"
                )
                cv2.rectangle(preview, (0, 0), (preview.shape[1], 52), (0, 0, 0), -1)
                cv2.putText(
                    preview,
                    overlay,
                    (18, 36),
                    cv2.FONT_HERSHEY_SIMPLEX,
                    0.85,
                    (70, 255, 70),
                    2,
                    cv2.LINE_AA,
                )
                displayed_frame = (
                    make_split_view(
                        preview,
                        image,
                        args.window_width,
                        preview_height,
                        (
                            f"Incoming JPEG (quality {jpeg_quality})"
                            if source_codec == "JPEG"
                            else "Incoming lossless RGB565 + Deflate"
                        ),
                    )
                    if args.split_view
                    else preview
                )
                cv2.imshow(WINDOW_NAME, displayed_frame)
                if expanded_window_open:
                    cv2.imshow(EXPANDED_WINDOW_NAME, image)
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), 27):
                    return False
                if key in RESOLUTION_KEYS:
                    selected_resolution = RESOLUTION_KEYS[key]
                    send_control(connection, f"RES {selected_resolution}")
                if key in (ord("+"), ord("=")):
                    if source_codec == "JPEG":
                        jpeg_quality = max(4, jpeg_quality - 2)
                        send_control(connection, f"QUALITY {jpeg_quality}")
                if key in (ord("-"), ord("_")):
                    if source_codec == "JPEG":
                        jpeg_quality = min(63, jpeg_quality + 2)
                        send_control(connection, f"QUALITY {jpeg_quality}")
                if key == ord("s"):
                    args.screenshots.mkdir(parents=True, exist_ok=True)
                    timestamp = time.strftime("%Y%m%d_%H%M%S")
                    extension = "png" if source_codec == "LOSSLESS" else "jpg"
                    destination = args.screenshots / f"camera_{timestamp}_{frame_id}.{extension}"
                    cv2.imwrite(str(destination), image)
                    print(f"Snapshot saved: {destination.resolve()}")
                if key == ord("f"):
                    fullscreen = not fullscreen
                    mode = cv2.WINDOW_FULLSCREEN if fullscreen else cv2.WINDOW_NORMAL
                    cv2.setWindowProperty(WINDOW_NAME, cv2.WND_PROP_FULLSCREEN, mode)
                    if not fullscreen:
                        cv2.resizeWindow(WINDOW_NAME, args.window_width, preview_height)
                if key == ord("e"):
                    if expanded_window_open:
                        cv2.destroyWindow(EXPANDED_WINDOW_NAME)
                        expanded_window_open = False
                    else:
                        open_expanded_window()
                        expanded_window_open = True
                if key == ord("v"):
                    mode_index = (NETWORK_MODES.index(args.network_mode) + 1) % len(NETWORK_MODES)
                    args.network_mode = NETWORK_MODES[mode_index]
                    print(f"Network mode switched to {args.network_mode}; reconnecting")
                    return True
                if cv2.getWindowProperty(WINDOW_NAME, cv2.WND_PROP_VISIBLE) < 1:
                    return False
                if (
                    expanded_window_open
                    and cv2.getWindowProperty(EXPANDED_WINDOW_NAME, cv2.WND_PROP_VISIBLE) < 1
                ):
                    expanded_window_open = False


def main() -> None:
    args = parse_args()
    try:
        keep_running = True
        while keep_running:
            try:
                keep_running = run_stream(args)
            except (ConnectionError, OSError, TimeoutError, ValueError) as error:
                print(f"Stream error: {error}; reconnecting in 2 seconds")
                time.sleep(2)
    finally:
        cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
