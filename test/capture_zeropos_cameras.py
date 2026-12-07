#!/usr/bin/python3
"""Save a two-second, horizontally stacked three-camera AVI preview."""

from __future__ import annotations

import struct
import sys
import time
from datetime import datetime
from pathlib import Path

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


DURATION_SECONDS = 2.0
OUTPUT_FPS = 30
STARTUP_TIMEOUT_SECONDS = 10.0
TOPICS = {
    "cam_left_wrist": "/dr02_pro_inference/cam_left_wrist/image_raw",
    "cam_high": "/dr02_pro_inference/cam_high/image_raw",
    "cam_right_wrist": "/dr02_pro_inference/cam_right_wrist/image_raw",
}


class AviWriter:
    """Minimal uncompressed RGB AVI writer with no third-party dependency."""

    def __init__(self, path: Path, width: int, height: int, fps: int) -> None:
        self.file = path.open("wb")
        self.width = width
        self.height = height
        self.fps = fps
        self.row_stride = ((width * 3 + 3) // 4) * 4
        self.frame_size = self.row_stride * height
        self.frame_count = 0
        self.index: list[tuple[int, int]] = []

        self.file.write(b"RIFF\x00\x00\x00\x00AVI ")
        self.file.write(b"LIST" + struct.pack("<I", 192) + b"hdrl")
        self.file.write(b"avih" + struct.pack("<I", 56))
        avih_start = self.file.tell()
        self.file.write(
            struct.pack(
                "<14I",
                round(1_000_000 / fps),
                self.frame_size * fps,
                0,
                0x10,
                0,
                0,
                1,
                self.frame_size,
                width,
                height,
                0,
                0,
                0,
                0,
            )
        )
        self.avih_frame_count_offset = avih_start + 16

        self.file.write(b"LIST" + struct.pack("<I", 116) + b"strl")
        self.file.write(b"strh" + struct.pack("<I", 56))
        strh_start = self.file.tell()
        self.file.write(
            struct.pack(
                "<4s4sIHHIIIIIIIIhhhh",
                b"vids",
                b"DIB ",
                0,
                0,
                0,
                0,
                1,
                fps,
                0,
                0,
                self.frame_size,
                0xFFFFFFFF,
                0,
                0,
                0,
                width,
                height,
            )
        )
        self.strh_frame_count_offset = strh_start + 32
        self.file.write(b"strf" + struct.pack("<I", 40))
        self.file.write(
            struct.pack(
                "<IiiHHIIiiII",
                40,
                width,
                height,
                1,
                24,
                0,
                self.frame_size,
                0,
                0,
                0,
                0,
            )
        )

        self.movi_list_offset = self.file.tell()
        self.file.write(b"LIST\x00\x00\x00\x00movi")

    def write(self, rgb: bytes) -> None:
        if len(rgb) != self.width * self.height * 3:
            raise ValueError("incorrect RGB frame size")
        bgr = bytearray(len(rgb))
        bgr[0::3] = rgb[2::3]
        bgr[1::3] = rgb[1::3]
        bgr[2::3] = rgb[0::3]
        source_stride = self.width * 3
        padding = b"\x00" * (self.row_stride - source_stride)
        frame = b"".join(
            bgr[row * source_stride : (row + 1) * source_stride] + padding
            for row in range(self.height - 1, -1, -1)
        )
        chunk_offset = self.file.tell() - (self.movi_list_offset + 8)
        self.file.write(b"00db" + struct.pack("<I", len(frame)) + frame)
        if len(frame) % 2:
            self.file.write(b"\x00")
        self.index.append((chunk_offset, len(frame)))
        self.frame_count += 1

    def close(self) -> None:
        if self.file.closed:
            return
        movi_end = self.file.tell()
        movi_size = movi_end - (self.movi_list_offset + 8)
        index_payload = b"".join(
            struct.pack("<4sIII", b"00db", 0x10, offset, size)
            for offset, size in self.index
        )
        self.file.write(b"idx1" + struct.pack("<I", len(index_payload)))
        self.file.write(index_payload)
        file_end = self.file.tell()
        self.file.seek(4)
        self.file.write(struct.pack("<I", file_end - 8))
        self.file.seek(self.movi_list_offset + 4)
        self.file.write(struct.pack("<I", movi_size))
        self.file.seek(self.avih_frame_count_offset)
        self.file.write(struct.pack("<I", self.frame_count))
        self.file.seek(self.strh_frame_count_offset)
        self.file.write(struct.pack("<I", self.frame_count))
        self.file.close()


class CameraCapture(Node):
    def __init__(self, output_path: Path) -> None:
        super().__init__("dr02_pro_zeropos_camera_capture")
        self.output_path = output_path
        self.started_at: float | None = None
        self.created_at = time.monotonic()
        self.done = False
        self.failed = False
        self.seen = {name: False for name in TOPICS}
        self.latest: dict[str, bytes | None] = {name: None for name in TOPICS}
        self.width = 0
        self.height = 0
        self.frames_written = 0
        self.video: AviWriter | None = None
        self.subscriptions = [
            self.create_subscription(
                Image,
                topic,
                lambda message, camera=name: self.on_image(camera, message),
                qos_profile_sensor_data,
            )
            for name, topic in TOPICS.items()
        ]
        self.timer = self.create_timer(1.0 / OUTPUT_FPS, self.record_frame)
        print("Waiting for all three DR02 Pro camera topics...")

    def on_image(self, camera: str, message: Image) -> None:
        if self.done:
            return
        if message.encoding != "rgb8" or message.step != message.width * 3:
            self.get_logger().error(
                f"{camera}: expected tightly packed rgb8, got encoding={message.encoding!r} step={message.step}"
            )
            self.failed = True
            self.done = True
            return

        rgb = bytes(message.data)
        expected_size = message.width * message.height * 3
        if len(rgb) != expected_size:
            self.get_logger().error(
                f"{camera}: expected {expected_size} bytes, received {len(rgb)}"
            )
            self.failed = True
            self.done = True
            return
        if self.width and (message.width != self.width or message.height != self.height):
            self.get_logger().error(
                f"{camera}: image size changed to {message.width}x{message.height}"
            )
            self.failed = True
            self.done = True
            return
        self.width = message.width
        self.height = message.height
        self.latest[camera] = rgb
        self.seen[camera] = True

    def start_video(self) -> None:
        output_width = self.width * len(TOPICS)
        self.video = AviWriter(
            self.output_path, output_width, self.height, OUTPUT_FPS
        )
        self.started_at = time.monotonic()
        print(
            f"All cameras ready; recording {DURATION_SECONDS:.1f} seconds at "
            f"{OUTPUT_FPS} FPS into {self.output_path}"
        )
        print("View order: cam_left_wrist | cam_high | cam_right_wrist")

    def compose_frame(self) -> bytes:
        row_bytes = self.width * 3
        cameras = [self.latest[name] for name in TOPICS]
        if any(image is None for image in cameras):
            raise RuntimeError("camera frame missing while composing video")
        return b"".join(
            b"".join(image[row * row_bytes : (row + 1) * row_bytes] for image in cameras)
            for row in range(self.height)
        )

    def finish_video(self) -> None:
        if self.video is None:
            return
        self.video.close()
        self.video = None

    def record_frame(self) -> None:
        now = time.monotonic()
        if self.started_at is None:
            if all(self.seen.values()):
                try:
                    self.start_video()
                except Exception as error:
                    self.get_logger().error(str(error))
                    self.failed = True
                    self.done = True
                return
            if now - self.created_at >= STARTUP_TIMEOUT_SECONDS:
                missing = [name for name, seen in self.seen.items() if not seen]
                self.get_logger().error(f"camera topic timeout; missing: {', '.join(missing)}")
                self.failed = True
                self.done = True
            return

        if self.frames_written >= round(DURATION_SECONDS * OUTPUT_FPS):
            try:
                self.finish_video()
            except Exception as error:
                self.get_logger().error(str(error))
                self.failed = True
            self.done = True
            return
        try:
            assert self.video is not None
            self.video.write(self.compose_frame())
            self.frames_written += 1
        except Exception as error:
            self.get_logger().error(f"video encoding failed: {error}")
            self.failed = True
            self.done = True


def main() -> int:
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    output_directory = Path(__file__).resolve().parent.parent / "log"
    output_directory.mkdir(parents=True, exist_ok=True)
    output_path = output_directory / f"camera_capture_{timestamp}.avi"
    rclpy.init()
    node = CameraCapture(output_path)
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.1)
    except KeyboardInterrupt:
        node.failed = True
    finally:
        try:
            node.finish_video()
        except Exception as error:
            node.get_logger().error(str(error))
            node.failed = True
        node.destroy_node()
        rclpy.shutdown()

    if not node.failed:
        print(f"Capture finished: {output_path}")
        print(f"  size: {node.width * len(TOPICS)}x{node.height}")
        print(f"  frames: {node.frames_written} at {OUTPUT_FPS} FPS")
    return 1 if node.failed else 0


if __name__ == "__main__":
    sys.exit(main())
