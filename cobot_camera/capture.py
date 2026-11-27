"""Capture each device in its own worker and share only the latest frames."""

from dataclasses import dataclass
from pathlib import Path
from threading import Lock
import time

import cv2
import numpy as np


STREAMS = ("side_view", "robot_depth", "robot_view", "top_view", "notebook_camera")
USB_STREAMS = {"side": "side_view", "top": "top_view", "notebook": "notebook_camera"}


@dataclass(frozen=True)
class Intrinsics:
    fx: float
    fy: float
    cx: float
    cy: float
    distortion_model: str
    coefficients: tuple[float, ...]


@dataclass(frozen=True)
class Frame:
    pixels: np.ndarray
    stamp_ns: int
    captured_at: float
    depth_units: float | None = None
    frame_id: str | None = None
    intrinsics: Intrinsics | None = None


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


def realsense_serial(serial, devices, video_sysfs=Path("/sys/class/video4linux")):
    """Resolve configured V4L2 aliases to the USB serial used by librealsense."""
    resolved_devices = set()
    serials = set()
    for device in filter(None, devices):
        try:
            video = Path(device).resolve(strict=True)
            sys_device = (video_sysfs / video.name / "device").resolve(strict=True)
        except FileNotFoundError as error:
            raise RuntimeError(f"RealSense device alias unavailable: {device}") from error
        if video in resolved_devices:
            raise RuntimeError("RealSense RGB and Depth aliases point to the same V4L2 node")
        resolved_devices.add(video)
        for parent in (sys_device, *sys_device.parents):
            if (parent / "idVendor").is_file() and (parent / "serial").is_file():
                serials.add((parent / "serial").read_text().strip())
                break
        else:
            raise RuntimeError(f"no USB serial for RealSense alias: {device}")

    if len(serials) > 1 or (serial and serials and serials != {serial}):
        raise RuntimeError("RealSense aliases and configured serial must identify the same camera")
    return serial or next(iter(serials), "")


def realsense_intrinsics(rs, frame):
    intrinsics = frame.get_profile().as_video_stream_profile().get_intrinsics()
    model = intrinsics.model
    coefficients = tuple(float(value) for value in intrinsics.coeffs)
    if model == rs.distortion.none:
        distortion_model, coefficients = "plumb_bob", (0.0,) * 5
    elif model == rs.distortion.brown_conrady:
        distortion_model = "plumb_bob"
    elif model == rs.distortion.kannala_brandt4:
        distortion_model, coefficients = "equidistant", coefficients[:4]
    else:
        # These RealSense-specific models are not interchangeable with ROS plumb_bob.
        distortion_model = f"realsense_{str(model).rsplit('.', 1)[-1]}"
    return Intrinsics(float(intrinsics.fx), float(intrinsics.fy),
                      float(intrinsics.ppx), float(intrinsics.ppy),
                      distortion_model, coefficients)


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
        color_intrinsics = depth_intrinsics = None
        while not stop.is_set():
            frameset = pipeline.wait_for_frames(1500)
            stamp_ns, captured_at = clock(), time.monotonic()
            if align:
                frameset = align.process(frameset)
            color = frameset.get_color_frame()
            depth = frameset.get_depth_frame()
            if not color or not depth:
                continue
            if color_intrinsics is None:
                color_intrinsics = realsense_intrinsics(rs, color)
                depth_intrinsics = color_intrinsics if align_depth else realsense_intrinsics(rs, depth)
            put(
                robot_view=Frame(np.asanyarray(color.get_data()).copy(), stamp_ns, captured_at,
                                 intrinsics=color_intrinsics),
                robot_depth=Frame(np.asanyarray(depth.get_data()).copy(), stamp_ns, captured_at,
                                  units, depth_frame_id, depth_intrinsics),
            )
    finally:
        pipeline.stop()
