"""Publish camera frames to independent ROS 2 and UDP consumers."""

import os
from threading import Event, Thread
import time

from builtin_interfaces.msg import Time
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, Image

from .capture import LatestFrames, STREAMS, USB_STREAMS, realsense_frames, realsense_serial, usb_frames
from .udp import UDP_OUTPUTS, parse_targets, stream_video


def set_image_metadata(message, stream, frame):
    sec, nanosec = divmod(frame.stamp_ns, 1_000_000_000)
    message.header.stamp = Time(sec=sec, nanosec=nanosec)
    message.header.frame_id = frame.frame_id or f"{stream}_optical_frame"
    message.height, message.width = frame.pixels.shape[:2]


def image_message(stream, frame):
    image = Image()
    set_image_metadata(image, stream, frame)
    is_depth = frame.depth_units is not None
    image.encoding = "16UC1" if is_depth else "bgr8"
    image.step = image.width * (2 if is_depth else 3)
    image.is_bigendian = False
    image.data = frame.pixels.astype("<u2", copy=False).tobytes() if is_depth else frame.pixels.tobytes()
    return image


def camera_info_message(stream, frame):
    info = CameraInfo()
    set_image_metadata(info, stream, frame)
    intrinsics = frame.intrinsics
    fx, fy, cx, cy = intrinsics.fx, intrinsics.fy, intrinsics.cx, intrinsics.cy
    info.distortion_model = intrinsics.distortion_model
    info.d = list(intrinsics.coefficients)
    info.k = [fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0]
    info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    info.p = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    return info


class CameraManager(Node):
    def __init__(self):
        super().__init__("camera_manager")
        self.stop = Event()
        self.cache = LatestFrames()
        self.workers = []
        self._last_published = {}

    def value(self, name, default):
        return self.declare_parameter(name, default).value

    def start(self):
        enable_ros = self.value("enable_ros", True)
        enable_udp = self.value("enable_udp", True)
        width = self.value("capture.width", 640)
        height = self.value("capture.height", 480)
        fps = self.value("capture.fps", 15)
        devices = {
            stream: self.value(f"capture.{role}_device", "")
            for role, stream in USB_STREAMS.items()
        }
        enabled_devices = [os.path.realpath(device) for device in devices.values() if device]
        if len(enabled_devices) != len(set(enabled_devices)):
            raise ValueError("assign a different device to each webcam")
        rs_devices = (
            self.value("capture.robot_view_device", ""),
            self.value("capture.robot_depth_device", ""),
        )
        rs_enabled = self.value("realsense.enabled", True)
        rs_options = (
            self.value("realsense.serial", ""),
            self.value("realsense.width", 640),
            self.value("realsense.height", 480),
            self.value("realsense.fps", 15),
            self.value("realsense.align_depth", False),
        )
        if min(width, height, fps, *rs_options[1:4]) <= 0:
            raise ValueError("camera width, height and fps must be positive")

        if not enable_ros and not enable_udp:
            self.get_logger().info("ROS image publication and UDP are disabled")
            return
        if enable_ros:
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
            self.publishers_by_stream = {
                stream: self.create_publisher(Image, f"/camera/{stream}/image_raw", qos)
                for stream in STREAMS
            }
            self.info_publishers = {
                stream: self.create_publisher(CameraInfo, f"/camera/{stream}/camera_info", qos)
                for stream in ("robot_view", "robot_depth")
            }
            self.start_worker("ROS images", self.publish_images)
        if enable_udp:
            self.start_udp()

        def clock():
            return self.get_clock().now().nanoseconds

        for stream, device in devices.items():
            if device:
                def capture(device=device, stream=stream):
                    usb_frames(device, width, height, fps, self.stop,
                               lambda frame: self.cache.put(**{stream: frame}), clock)
                self.start_worker(f"{stream} ({device})", capture)
        if rs_enabled:
            try:
                import pyrealsense2 as rs
            except ImportError:
                self.get_logger().error("pyrealsense2 missing; RealSense RGB and depth disabled")
            else:
                def capture_realsense():
                    serial, *profile = rs_options
                    detected_serial = realsense_serial(serial, rs_devices)
                    realsense_frames(rs, detected_serial, *profile, self.stop, self.cache.put,
                                     clock, self.get_logger().info)

                self.start_worker("RealSense RGB-D", capture_realsense)

    def start_udp(self):
        targets = self.declare_parameter(
            "udp.targets", [], ParameterDescriptor(dynamic_typing=True)
        ).value
        layout = self.value("udp.layout", "rgb")
        codec = self.value("udp.codec", "h264")
        width = self.value("udp.tile_width", 640)
        height = self.value("udp.tile_height", 480)
        fps = self.value("udp.fps", 15)
        bitrate = self.value("udp.bitrate", 1200)
        stale = self.value("udp.stale_seconds", 2.0)
        depth_max = self.value("udp.depth_max_m", 3.0)
        try:
            if not isinstance(targets, list) or not all(isinstance(item, str) for item in targets):
                raise ValueError("udp.targets must be a list of IPv4:port strings")
            if codec != "h264" or layout not in UDP_OUTPUTS:
                raise ValueError(f"UDP requires H.264 with one of these layouts: {', '.join(UDP_OUTPUTS)}")
            if min(width, height, fps, bitrate, stale, depth_max) <= 0 or width % 4 or height % 2:
                raise ValueError("UDP settings must be positive, width divisible by 4 and height even")
            destinations = parse_targets(targets, layout)
            if not destinations:
                self.get_logger().info("UDP has no configured destinations")
                return
            import gi
            gi.require_version("Gst", "1.0")
            from gi.repository import Gst
            Gst.init(None)
            required = ("appsrc", "videoconvert", "x264enc", "rtph264pay", "multiudpsink")
            missing = [element for element in required if not Gst.ElementFactory.find(element)]
            if missing:
                raise RuntimeError(f"missing GStreamer elements: {', '.join(missing)}")
        except (ImportError, RuntimeError, ValueError) as error:
            self.get_logger().error(f"UDP unavailable: {error}")
            return
        self.get_logger().info(f"UDP {layout}: {', '.join(targets)}")
        self.start_worker("UDP", lambda: stream_video(
            Gst, self.stop, self.cache, destinations, layout, width, height, fps,
            bitrate, stale, depth_max
        ))

    def start_worker(self, name, run):
        def retry():
            while not self.stop.is_set():
                try:
                    run()
                except Exception as error:
                    if self.stop.is_set():
                        break
                    self.get_logger().error(f"{name}: {error}; retrying in 2 s")
                    self.stop.wait(2.0)
                else:
                    return

        thread = Thread(target=retry, name=name, daemon=True)
        self.workers.append(thread)
        thread.start()

    def publish_images(self):
        while not self.stop.wait(0.01):
            for stream, frame in self.cache.snapshot().items():
                if time.monotonic() - frame.captured_at > 0.5:
                    continue
                if frame.intrinsics is not None and stream in self.info_publishers:
                    self.publish_latest(self.info_publishers[stream], frame, camera_info_message, stream)
                self.publish_latest(self.publishers_by_stream[stream], frame, image_message, stream)

    def publish_latest(self, publisher, frame, make_message, stream):
        if self._last_published.get(publisher.topic_name) == frame.captured_at:
            return
        if publisher.get_subscription_count():
            publisher.publish(make_message(stream, frame))
            self._last_published[publisher.topic_name] = frame.captured_at

    def shutdown_workers(self):
        self.stop.set()
        for worker in self.workers:
            worker.join(timeout=2.0)
            if worker.is_alive():
                self.get_logger().warning(f"worker still stopping: {worker.name}")


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = CameraManager()
        node.start()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.shutdown_workers()
            node.destroy_node()
        rclpy.try_shutdown()
