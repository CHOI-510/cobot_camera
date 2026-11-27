"""RTP/H.264 monitor video with bounded queues and one encoder per output."""

import ipaddress
import time

import cv2
import numpy as np
from .capture import STREAMS


UDP_OUTPUTS = {
    "mosaic": ("mosaic",),
    "individual": STREAMS,
    "rgb": ("top_view", "side_view", "robot_view"),
}


def parse_targets(targets, layout):
    addresses = []
    used_ports = set()
    count = len(UDP_OUTPUTS[layout])
    for target in dict.fromkeys(targets):
        address_text, separator, port_text = target.rpartition(":")
        if not separator:
            raise ValueError(f"expected IPv4:port, got {target!r}")
        address = ipaddress.IPv4Address(address_text)
        port = int(port_text)
        if address.is_multicast or address.is_unspecified or int(address) == 0xFFFFFFFF:
            raise ValueError(f"expected unicast IPv4, got {address}")
        if not 1 <= port <= 65536 - count:
            raise ValueError(f"port out of range for {layout}: {port}")
        for offset in range(count):
            endpoint = (address, port + offset)
            if endpoint in used_ports:
                raise ValueError(f"overlapping destination ports at {address}:{port + offset}")
            used_ports.add(endpoint)
        addresses.append((address, port))
    return addresses


def make_tile(stream, frame, width, height, depth_max_m):
    if frame is None:
        tile = np.zeros((height, width, 3), dtype=np.uint8)
        label = f"{stream} / NO SIGNAL"
    else:
        pixels = frame.pixels
        if frame.depth_units is not None:
            values = np.clip(pixels * (255 * frame.depth_units / depth_max_m), 0, 255)
            pixels = cv2.applyColorMap(values.astype(np.uint8), cv2.COLORMAP_TURBO)
            pixels[frame.pixels == 0] = 0
        tile = cv2.resize(pixels, (width, height), interpolation=cv2.INTER_AREA)
        label = stream
    cv2.putText(tile, label, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
    return tile


def _pipeline(Gst, width, height, fps, bitrate, clients):
    pipeline = Gst.parse_launch(
        f'appsrc name=frames caps="video/x-raw,format=BGR,width={width},height={height},framerate={fps}/1" '
        "is-live=true do-timestamp=true format=time block=false max-buffers=1 leaky-type=downstream "
        "! videoconvert ! video/x-raw,format=I420 "
        f"! x264enc tune=zerolatency speed-preset=ultrafast bitrate={bitrate} key-int-max={fps} bframes=0 "
        "! rtph264pay pt=96 mtu=1200 config-interval=-1 "
        "! multiudpsink name=udp sync=false async=false send-duplicates=false"
    )
    pipeline.get_by_name("udp").set_property("clients", clients)
    return pipeline


def stream_video(Gst, stop, cache, targets, layout, width, height, fps, bitrate, stale, depth_max_m):
    mosaic = layout == "mosaic"
    output_size = (3 * width, 2 * height) if mosaic else (width, height)
    output_names = UDP_OUTPUTS[layout]
    tile_names = STREAMS if mosaic else output_names
    pipelines = {}
    try:
        for index, name in enumerate(output_names):
            clients = ",".join(f"{address}:{port + index}" for address, port in targets)
            pipeline = _pipeline(Gst, *output_size, fps, bitrate, clients)
            pipelines[name] = pipeline
            if pipeline.set_state(Gst.State.PLAYING) == Gst.StateChangeReturn.FAILURE:
                raise RuntimeError(f"failed to open UDP stream {name}")
        while not stop.is_set():
            start = time.monotonic()
            frames = cache.snapshot()
            tiles = {}
            for name in tile_names:
                frame = frames.get(name)
                if frame is not None and start - frame.captured_at > stale:
                    frame = None
                tiles[name] = make_tile(name, frame, width, height, depth_max_m)
            if mosaic:
                first, second, third, fourth, fifth = tiles.values()
                tiles = {"mosaic": np.vstack((
                    np.hstack((first, second, third)),
                    np.hstack((fourth, fifth, np.zeros_like(fifth))),
                ))}
            for name, pixels in tiles.items():
                pipeline = pipelines[name]
                error = pipeline.get_bus().pop_filtered(Gst.MessageType.ERROR)
                if error:
                    raise RuntimeError(f"{name}: {error.parse_error()[0]}")
                source = pipeline.get_by_name("frames")
                result = source.emit("push-buffer", Gst.Buffer.new_wrapped(pixels.tobytes()))
                if result != Gst.FlowReturn.OK:
                    raise RuntimeError(f"{name}: GStreamer push returned {result.value_nick}")
            stop.wait(max(0.0, 1.0 / fps - (time.monotonic() - start)))
    finally:
        for pipeline in pipelines.values():
            pipeline.set_state(Gst.State.NULL)
