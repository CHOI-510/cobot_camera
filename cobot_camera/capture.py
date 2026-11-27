"""Capture each device in its own worker and share only the latest frames."""

from dataclasses import dataclass
from threading import Lock
import time

import cv2
import numpy as np


STREAMS = ("side_view", "robot_depth", "robot_view", "top_view", "notebook_camera")
USB_STREAMS = {"side": "side_view", "top": "top_view", "notebook": "notebook_camera"}


@dataclass(frozen=True)
class Frame:
    pixels: np.ndarray
    stamp_ns: int
    captured_at: float
    depth_units: float | None = None
    frame_id: str | None = None


class LatestFrames:
    def __init__(self):
        self._frames = {}
        self._lock = Lock()

    def put(self, **frames):
        with self._lock:
            self._frames.update(frames)

    def snapshot(self):
        with self._lock:
            return self._frames.copy()


def usb_frames(device, width, height, fps, stop, emit, clock):
    camera = cv2.VideoCapture(device, cv2.CAP_V4L2)
    try:
        if not camera.isOpened():
            raise RuntimeError(f"could not open {device}")
        camera.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        camera.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        camera.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        camera.set(cv2.CAP_PROP_FPS, fps)
        while not stop.is_set():
            ok, pixels = camera.read()
            if not ok:
                raise RuntimeError(f"could not read {device}")
            emit(Frame(pixels, clock(), time.monotonic()))
    finally:
        camera.release()


def realsense_frames(rs, serial, width, height, fps, align_depth, stop, put, clock, log):
    pipeline = rs.pipeline()
    config = rs.config()
    if serial:
        config.enable_device(serial)
    config.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
    config.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)
    profile = pipeline.start(config)
    try:
        align = rs.align(rs.stream.color) if align_depth else None
        units = profile.get_device().first_depth_sensor().get_depth_scale()
        log(f"RealSense depth scale {units:g} m/unit; aligned={align_depth}")
        depth_frame_id = "robot_view_optical_frame" if align_depth else "robot_depth_optical_frame"
        while not stop.is_set():
            frameset = pipeline.wait_for_frames(1500)
            stamp_ns, captured_at = clock(), time.monotonic()
            if align:
                frameset = align.process(frameset)
            color = frameset.get_color_frame()
            depth = frameset.get_depth_frame()
            if not color or not depth:
                continue
            put(
                robot_view=Frame(np.asanyarray(color.get_data()).copy(), stamp_ns, captured_at),
                robot_depth=Frame(
                    np.asanyarray(depth.get_data()).copy(), stamp_ns, captured_at, units, depth_frame_id
                ),
            )
    finally:
        pipeline.stop()
